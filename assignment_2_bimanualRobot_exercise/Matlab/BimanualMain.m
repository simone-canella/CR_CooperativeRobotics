function BimanualMain()
%BIMANUALMAIN Assemble and run the two-Panda task-priority simulation.
%
% The control vector is q_dot = [q_dot_left; q_dot_right]. At every sample the
% active task hierarchy computes this fourteen-dimensional reference,
% BimanualSim integrates it, UDPInterface sends the resulting state or command,
% and SimulationLogger stores the signals required for analysis.

%% Make exercise dependencies visible to MATLAB
clc;
clear;
addpath('./tools');
addpath('./icat');
addpath('./tpik');

%% Configure the simulation
dt = 0.005;
endTime = 20;
realRobot = false;

% Each PandaArm loads the common mechanical model from panda.mat. The two instances differ only through their fixed world-to-base transforms.
wTbLeft = eye(4);

l_p_r = [1.06 -0.01 0.0]'; % 3x1 position vector of right arm wrt left arm
rotationArm_angle = pi;    % right arm rotation angle wrt left arm
l_Rz_r = [cos(rotationArm_angle) -sin(rotationArm_angle) 0;
    sin(rotationArm_angle)   cos(rotationArm_angle) 0;
    0                    0                 1];

wTbRight = [    l_Rz_r    l_p_r;
    0,  0,  0,    1  ];

% Transformation matrix of tool wrt end-effector
e_p_t = [0.0 0.0 0.2104]'; % 3x1 position vector of tool wrt end-effector
tool_angle = deg2rad(-44.9949);
e_Rz_t = [cos(tool_angle) -sin(tool_angle) 0;
    sin(tool_angle)  cos(tool_angle) 0;
    0                 0        1];

eTt = [    e_Rz_t    e_p_t;
    0,  0,  0,    1  ];

% Define arms and system
leftArm = PandaArm(wTbLeft);
rightArm = PandaArm(wTbRight);
bimanualSystem = BimanualSim(dt, leftArm, rightArm, endTime);

bimanualSystem.leftArm.eTt = eTt;
bimanualSystem.rightArm.eTt = eTt;

%% Define the object and individual tool goals
objectPosition = [0.5; 0; 0.59];
objectOrientation = RPYToRotationMatrix(0, 0, 0);

objectLenght = 0.12;

% Grasping points wrt object position
toolGoalPosition_left = objectPosition - [objectLenght/2; 0; 0]; % [0.44; 0; 0.59]
toolGoalPosition_right = objectPosition + [objectLenght/2; 0; 0]; % [0.56; 0; 0.59]

% Tool goal orientations
% Left tool goal orientation: Roll = 180°, Pitch = -30°, Yaw = 0°
toolGoalOrientation_left = RPYToRotationMatrix(pi, deg2rad(-30), 0);

% Right tool goal orientation: Roll = 180°, Pitch = +30°, Yaw = 0°
toolGoalOrientation_right = RPYToRotationMatrix(pi, deg2rad(30), 0);

leftArm.setGoal(objectPosition, objectOrientation, toolGoalPosition_left, toolGoalOrientation_left);
rightArm.setGoal(objectPosition, objectOrientation, toolGoalPosition_right, toolGoalOrientation_right);

% Object target pose for Phase 2
wTog = [RPYToRotationMatrix(0, 0, 0) [0.65; -0.35; 0.28]; 0 0 0 1];
leftArm.setObjectGoal(wTog);
rightArm.setObjectGoal(wTog);

%% Define named actions as strict-priority task stacks
% Define Phase 1 Priority Task Hierarchy
minimumManipulability = 0.06;
manipulabilityActivationThreshold = 0.07;

% PHASE 1: reach and grasp object
% Joint Limits Safety Tasks (Highest Priority)
leftJointLimitsTask  = TaskJointLimits(leftArm, "left");
rightJointLimitsTask = TaskJointLimits(rightArm, "right");

% Minimum Altitude Safety Tasks
leftMinimumAltitudeTask  = TaskMinimumAltitude(leftArm, "left");
rightMinimumAltitudeTask = TaskMinimumAltitude(rightArm, "right");

% Manipulability Optimization Tasks
leftManipulabilityTask = TaskManipulability(leftArm, "left", "left manipulability", minimumManipulability, manipulabilityActivationThreshold);
rightManipulabilityTask = TaskManipulability(rightArm, "right", "right manipulability", minimumManipulability, manipulabilityActivationThreshold);

% Operational Tool Pose Tasks (Lowest Priority)
leftToolTask = TaskTool(leftArm, "left", "left tool");
rightToolTask = TaskTool(rightArm, "right", "right tool");

% Stack tasks strictly from Level 1 down to Level 4
goToObjectTasks = {leftJointLimitsTask, rightJointLimitsTask, ...
    leftMinimumAltitudeTask, rightMinimumAltitudeTask, ...
    leftManipulabilityTask, rightManipulabilityTask, ...
    leftToolTask, rightToolTask
    };

% PHASE 2: move object after grasping it


% PHASE 3: stop

% Register actions
actionManager = ActionManager(bimanualSystem);
actionManager.addAction("go to object", goToObjectTasks);
actionManager.setCurrentAction("go to object");

%% Initialize communication and logging
robotUDP = UDPInterface(realRobot);
logger = SimulationLogger(bimanualSystem, goToObjectTasks);

%% Run the closed-loop kinematic simulation
phase = 1; % 1: go to object, 2: move object, 3: stop
positionTollerance = 1e-3;    % 1mm
orientationTollerance = 1e-2; % 0.57deg

leftHasGrasped = false;
rightHasGrasped = false;

tic
for step = 1:bimanualSystem.maxSteps
    % In real-robot mode, replace simulated configuration with latest measurements
    [q_left, q_right] = robotUDP.receive(bimanualSystem.time);
    if realRobot
        bimanualSystem.leftArm.q = q_left;
        bimanualSystem.rightArm.q = q_right;
        bimanualSystem.updateKinematics();
    end

    if phase == 1
        if norm(leftArm.positionError)  < positionTollerance && norm(leftArm.orientationError)  < orientationTollerance;
            leftHasGrasped = true;
        end

        if norm(rightArm.positionError) < positionTollerance && norm(rightArm.orientationError) < orientationTollerance;
            rightHasGrasped = true;
        end

        if leftHasGrasped && rightHasGrasped
            fprintf("\n OBJECT GRASPED \n");
            phase = 2;
            % Action transition to "move object" will be triggered here in Phase 2
        end
    end

    % Update active tasks and solve strict-priority hierarchy
    q_dot = actionManager.computeICAT();

    % Integrate both arms and refresh transforms and Jacobians
    bimanualSystem.step(q_dot);

    % Send commands over UDP and store sample log
    robotUDP.send(bimanualSystem.time, bimanualSystem);
    logger.update(bimanualSystem.time, bimanualSystem.loopCounter);

    if mod(step, round(1/dt)) == 0
        fprintf('\n t = %.2f s\n', bimanualSystem.time);

        % Left arm tool pose logging
        pos_leftToolArm = bimanualSystem.leftArm.wTt(1:3, 4);
        [r_l, p_l, y_l] = RotationMatrixToRPY(bimanualSystem.leftArm.wTt(1:3, 1:3));
        rpy_deg_leftToolArm = rad2deg([r_l; p_l; y_l]);

        [r_g_l, p_g_l, y_g_l] = RotationMatrixToRPY(toolGoalOrientation_left);
        rpy_deg_leftToolGoal = rad2deg([r_g_l; p_g_l; y_g_l]);

        % Right arm tool pose logging
        pos_rightToolArm = bimanualSystem.rightArm.wTt(1:3, 4);
        [r_r, p_r, y_r] = RotationMatrixToRPY(bimanualSystem.rightArm.wTt(1:3, 1:3));
        rpy_deg_rightToolArm = rad2deg([r_r; p_r; y_r]);

        [r_g_r, p_g_r, y_g_r] = RotationMatrixToRPY(toolGoalOrientation_right);
        rpy_deg_rightToolGoal = rad2deg([r_g_r; p_g_r; y_g_r]);

        % Console Output
        fprintf('LEFT actual Pos: [%.2f, %.2f, %.2f] m | actual RPY: [%.2f°, %.2f°, %.2f°]\n', ...
            pos_leftToolArm(1), pos_leftToolArm(2), pos_leftToolArm(3), ...
            rpy_deg_leftToolArm(1), rpy_deg_leftToolArm(2), rpy_deg_leftToolArm(3));
        fprintf('LEFT goal Pos:   [%.2f, %.2f, %.2f] m | goal RPY:   [%.2f°, %.2f°, %.2f°]\n', ...
            toolGoalPosition_left(1), toolGoalPosition_left(2), toolGoalPosition_left(3), ...
            rpy_deg_leftToolGoal(1), rpy_deg_leftToolGoal(2), rpy_deg_leftToolGoal(3));
        fprintf('RIGHT actual Pos: [%.2f, %.2f, %.2f] m | actual RPY: [%.2f°, %.2f°, %.2f°]\n', ...
            pos_rightToolArm(1), pos_rightToolArm(2), pos_rightToolArm(3), ...
            rpy_deg_rightToolArm(1), rpy_deg_rightToolArm(2), rpy_deg_rightToolArm(3));
        fprintf('RIGHT goal Pos:   [%.2f, %.2f, %.2f] m | goal RPY:   [%.2f°, %.2f°, %.2f°]\n', ...
            toolGoalPosition_right(1), toolGoalPosition_right(2), toolGoalPosition_right(3), ...
            rpy_deg_rightToolGoal(1), rpy_deg_rightToolGoal(2), rpy_deg_rightToolGoal(3));
    end
    SlowdownToRealtime(dt);
end

%% Review results and release communication resources
logger.plotAll();
delete(robotUDP);
end