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

% Base transforms
wTbLeft = eye(4);

l_p_r = [1.06; -0.01; 0.0]; % 3x1 position vector of right arm wrt left arm
rotationArm_angle = pi;     % Right arm rotation angle wrt left arm
l_Rz_r = [cos(rotationArm_angle), -sin(rotationArm_angle), 0;
          sin(rotationArm_angle),  cos(rotationArm_angle), 0;
          0,                    0,                 1];

wTbRight = [l_Rz_r,   l_p_r;
            0, 0, 0,    1  ];

% Transformation matrix of tool wrt end-effector
e_p_t = [0.0; 0.0; 0.2104]; 
tool_angle = deg2rad(-44.9949);
e_Rz_t = [cos(tool_angle), -sin(tool_angle), 0;
          sin(tool_angle),  cos(tool_angle), 0;
          0,                0,                1];

eTt = [e_Rz_t,   e_p_t;
       0, 0, 0,    1  ];

% Define arms and system
leftArm  = PandaArm(wTbLeft);
rightArm = PandaArm(wTbRight);
bimanualSystem = BimanualSim(dt, leftArm, rightArm, endTime);

bimanualSystem.leftArm.eTt  = eTt;
bimanualSystem.rightArm.eTt = eTt;

%% Define the object and individual tool goals
objectPosition    = [0.5; 0; 0.59];
objectOrientation = RPYToRotationMatrix(0, 0, 0);

objectLength = 0.12;

% Grasping points wrt object position for Phase 1
toolGoalPosition_left  = objectPosition - [objectLength/2; 0; 0]; 
toolGoalPosition_right = objectPosition + [objectLength/2; 0; 0]; 

% Tool goal orientations for Phase 1
toolGoalOrientation_left  = RPYToRotationMatrix(pi, deg2rad(-30), 0);
toolGoalOrientation_right = RPYToRotationMatrix(pi, deg2rad(30), 0);

leftArm.setGoal(objectPosition, objectOrientation, toolGoalPosition_left, toolGoalOrientation_left);
rightArm.setGoal(objectPosition, objectOrientation, toolGoalPosition_right, toolGoalOrientation_right);

% Object target pose for Phase 2
wTog = [RPYToRotationMatrix(0, 0, 0), [0.65; -0.35; 0.28]; 
        0, 0, 0, 1];
leftArm.setObjectGoal(wTog);
rightArm.setObjectGoal(wTog);

%% Define named actions as strict-priority task stacks
minimumManipulability = 0.02;
manipulabilityActivationThreshold = 0.03;

% --- Instantiate Task Objects ---
leftJointLimitsTask  = TaskJointLimits(leftArm, "left");
rightJointLimitsTask = TaskJointLimits(rightArm, "right");

leftMinimumAltitudeTask  = TaskMinimumAltitude(leftArm, "left");
rightMinimumAltitudeTask = TaskMinimumAltitude(rightArm, "right");

toolCollisionAvoidanceTask = TaskToolCollisionAvoidance(leftArm, rightArm, 0.06, 0.04);

leftManipulabilityTask  = TaskManipulability(leftArm, "left", "left manipulability", minimumManipulability, manipulabilityActivationThreshold);
rightManipulabilityTask = TaskManipulability(rightArm, "right", "right manipulability", minimumManipulability, manipulabilityActivationThreshold);

leftToolTask  = TaskTool(leftArm, "left", "left tool");
rightToolTask = TaskTool(rightArm, "right", "right tool");

okcTask = TaskObjectKinematicConstraint(leftArm, rightArm);
moveObjectTask = TaskMoveObject(leftArm, rightArm);

% --- Stack Task Hierarchies ---
% PHASE 1: Reach and grasp object
goToObjectTasks = {leftJointLimitsTask, rightJointLimitsTask, ...
    leftMinimumAltitudeTask, rightMinimumAltitudeTask, ...
    toolCollisionAvoidanceTask, ...
    leftManipulabilityTask, rightManipulabilityTask, ...
    leftToolTask, rightToolTask};

% PHASE 2: Transport object cooperatively after grasping
moveObjectTasks = {leftJointLimitsTask, rightJointLimitsTask, ...
    leftMinimumAltitudeTask, rightMinimumAltitudeTask, ...
    toolCollisionAvoidanceTask, ...
    leftManipulabilityTask, rightManipulabilityTask, ...
    okcTask, ...
    moveObjectTask};

% PHASE 3: Stop motion (Only Minimum Altitude Safety active, per PDF Step 4)
stopTasks = {leftMinimumAltitudeTask, rightMinimumAltitudeTask};

% Register actions with ActionManager
actionManager = ActionManager(bimanualSystem);
actionManager.addAction("go to object", goToObjectTasks);
actionManager.addAction("move object", moveObjectTasks);
actionManager.addAction("stop", stopTasks);
actionManager.setCurrentAction("go to object");

%% Initialize communication and logging
robotUDP = UDPInterface(realRobot);

allTasks = {leftJointLimitsTask, rightJointLimitsTask, ...
    leftMinimumAltitudeTask, rightMinimumAltitudeTask, ...
    toolCollisionAvoidanceTask, ...
    leftManipulabilityTask, rightManipulabilityTask, ...
    leftToolTask, rightToolTask, ...
    okcTask, moveObjectTask};
logger = SimulationLogger(bimanualSystem, allTasks);

%% Run the closed-loop kinematic simulation
phase = 1; % 1: go to object, 2: move object, 3: stop

% Tightened tolerances for exact convergence
posTol_phase1 = 0.001; % 1 mm
oriTol_phase1 = 0.002; % ~0.11 deg

posTol_phase2 = 0.002; % 2 mm
oriTol_phase2 = 0.005; % ~0.29 deg

tTo_left = eye(4);   % Relative transform from left tool to object center at grasp

tic
for step = 1:bimanualSystem.maxSteps
    [q_left, q_right] = robotUDP.receive(bimanualSystem.time);
    if realRobot
        bimanualSystem.leftArm.q  = q_left;
        bimanualSystem.rightArm.q = q_right;
        bimanualSystem.updateKinematics();
    end

    % --- Phase 1 to Phase 2 Transition Logic ---
    if phase == 1
        [angErrLeft,  posErrLeft]  = CartesianError(leftArm.wTg,  leftArm.wTt);
        [angErrRight, posErrRight] = CartesianError(rightArm.wTg, rightArm.wTt);

        leftHasGrasped  = (norm(posErrLeft)  < posTol_phase1) && (norm(angErrLeft)  < oriTol_phase1);
        rightHasGrasped = (norm(posErrRight) < posTol_phase1) && (norm(angErrRight) < oriTol_phase1);

        if leftHasGrasped && rightHasGrasped
            fprintf('\n === OBJECT GRASPED: SWITCHING TO PHASE 2 === \n');
            phase = 2;
            actionManager.setCurrentAction("move object");

            % Capture fixed relative transformation between left tool tip and object center frame
            tTo_left = leftArm.wTt \ leftArm.wTo;
        end

    % --- Phase 2 to Phase 3 Transition Logic ---
    elseif phase == 2
        current_wTo  = leftArm.wTt * tTo_left;
        leftArm.wTo  = current_wTo;
        rightArm.wTo = current_wTo;

        [angErrObj, posErrObj] = CartesianError(leftArm.wTog, leftArm.wTo);
        if norm(posErrObj) < posTol_phase2 && norm(angErrObj) < oriTol_phase2
            fprintf('\n === TARGET POSE REACHED: SWITCHING TO PHASE 3 (STOP) === \n');
            phase = 3;
            actionManager.setCurrentAction("stop");
        end

    elseif phase == 3
        % Maintain pose visualization in Phase 3
        current_wTo  = leftArm.wTt * tTo_left;
        leftArm.wTo  = current_wTo;
        rightArm.wTo = current_wTo;
    end

    % Update active tasks and solve strict-priority hierarchy
    q_dot = actionManager.computeICAT();

    % Integrate both arms and refresh transforms and Jacobians
    bimanualSystem.step(q_dot);

    % Send commands over UDP and store sample log
    robotUDP.send(bimanualSystem.time, bimanualSystem);
    logger.update(bimanualSystem.time, bimanualSystem.loopCounter);

    % --- Periodic Console Progress Output (Every 1 Second) ---
    if mod(step, round(1/dt)) == 0
        fprintf('\nt = %.2f s, phase: %d \n', bimanualSystem.time, phase);

        if phase == 1
            pos_leftToolArm = bimanualSystem.leftArm.wTt(1:3, 4);
            [r_l, p_l, y_l] = RotationMatrixToRPY(bimanualSystem.leftArm.wTt(1:3, 1:3));
            rpy_deg_leftToolArm = rad2deg([r_l; p_l; y_l]);

            [r_g_l, p_g_l, y_g_l] = RotationMatrixToRPY(toolGoalOrientation_left);
            rpy_deg_leftToolGoal = rad2deg([r_g_l; p_g_l; y_g_l]);

            pos_rightToolArm = bimanualSystem.rightArm.wTt(1:3, 4);
            [r_r, p_r, y_r] = RotationMatrixToRPY(bimanualSystem.rightArm.wTt(1:3, 1:3));
            rpy_deg_rightToolArm = rad2deg([r_r; p_r; y_r]);

            [r_g_r, p_g_r, y_g_r] = RotationMatrixToRPY(toolGoalOrientation_right);
            rpy_deg_rightToolGoal = rad2deg([r_g_r; p_g_r; y_g_r]);

            fprintf('LEFT actual Pos:  [%.2f, %.2f, %.2f] m | actual RPY: [%.2f°, %.2f°, %.2f°]\n', ...
                pos_leftToolArm(1), pos_leftToolArm(2), pos_leftToolArm(3), ...
                rpy_deg_leftToolArm(1), rpy_deg_leftToolArm(2), rpy_deg_leftToolArm(3));
            fprintf('LEFT goal Pos:    [%.2f, %.2f, %.2f] m  | goal RPY:   [%.2f°, %.2f°, %.2f°]\n', ...
                toolGoalPosition_left(1), toolGoalPosition_left(2), toolGoalPosition_left(3), ...
                rpy_deg_leftToolGoal(1), rpy_deg_leftToolGoal(2), rpy_deg_leftToolGoal(3));
            fprintf('RIGHT actual Pos: [%.2f, %.2f, %.2f] m | actual RPY: [%.2f°, %.2f°, %.2f°]\n', ...
                pos_rightToolArm(1), pos_rightToolArm(2), pos_rightToolArm(3), ...
                rpy_deg_rightToolArm(1), rpy_deg_rightToolArm(2), rpy_deg_rightToolArm(3));
            fprintf('RIGHT goal Pos:   [%.2f, %.2f, %.2f] m  | goal RPY:   [%.2f°, %.2f°, %.2f°]\n', ...
                toolGoalPosition_right(1), toolGoalPosition_right(2), toolGoalPosition_right(3), ...
                rpy_deg_rightToolGoal(1), rpy_deg_rightToolGoal(2), rpy_deg_rightToolGoal(3));

        elseif phase == 2 || phase == 3
            pos_object = leftArm.wTo(1:3, 4);
            posGoal_object = leftArm.wTog(1:3, 4);

            fprintf('OBJECT actual Pos: [%.2f, %.2f, %.2f] m \nOBJECT Goal Pos: [%.2f, %.2f, %.2f] m\n', ...
                pos_object(1), pos_object(2), pos_object(3), ...
                posGoal_object(1), posGoal_object(2), posGoal_object(3));
        end
    end
    SlowdownToRealtime(dt);
end

%% Review results and release communication resources
logger.plotAll();
delete(robotUDP);
end