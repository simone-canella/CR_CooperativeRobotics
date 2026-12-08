%% ROBUST UVMS TASK-PRIORITY EXERCISE
% This script assembles the main blocks of the control architecture:
%
%   task definitions -> ActionManager/iCAT -> kinematic simulator -> Unity
%
% At every iteration, the Kinematic Control Layer computes the system velocity ydot = [q_dot; v_nu].
% UvmsSim integrates this reference directly; in a real robot, a Dynamic Control Layer would track the same reference.
%
% Run this script with the current MATLAB folder set to the template root so that the relative paths below resolve consistently.

%% Make exercise dependencies visible to MATLAB
addpath('./tools');
addpath('./icat');
addpath('./robust_robot');
addpath('./tpik');
clc; clear; close all;

%% Configure and initialize the simulation
% dt is both the integration step and the nominal controller sample time.
dt       = 0.005;
%endTime  = 50;
endTime = 90;
%endTime  = 120;


% UvmsModel owns state and kinematics; UvmsSim updates that shared handle.
robotModel = UvmsModel();
sim = UvmsSim(dt, robotModel, endTime);

% Unity is used only as viewer/sensor endpoint; it is not the simulator.
unity = UnityInterface("127.0.0.1");

%% Select Exercise:
% 1.1 = Vehicle Position Task
% 1.2 = Vehicle Position and Orientation Task
% 2   = Vehicle Horizontal Attitude Safety Task
% 3.1 = Vehicle Minimum Safety Altitude Task (Situation 1: Goal too close to seafloor)
% 3.2 = Vehicle Minimum Safety Altitude Task (Situation 2: Goal far away from seafloor)
% 4   = Multple Actions: Vehicle Safe Navigation + Vehicle Landing 
exercise_number = 4;

%% Instantiate Tasks
task_tool = TaskTool();                                               % Achieve a specific position and orientation with the tool
task_vehicle_position = TaskVehiclePosition();                        % Achieve a specific position with the vehicle
task_vehicle_position_orientation = TaskVehiclePositionOrientation(); % Achieve a specific position and orientation with the vehicle
task_horizontal_attitude = TaskVehicleHorizontalAttitude();           % Maintain an horizontal attitude with the vehicle
task_minimum_altitude = TaskVehicleMinimumAltitude();                 % Navigate above a certain minimum altitude
task_landing = TaskVehicleLanding();                                  % Bring the vehicle altitude to zero

%% Configure Priority Stack based on Exercise Selection
switch exercise_number
    case 1.1
        % Level 1: Position Task | Level 2: Tool Task
        move_vehicle_tasks = {task_vehicle_position, task_tool};

    case 1.2
        % Level 1: Position+Orientation Task | Level 2: Tool Task
        move_vehicle_tasks = {task_vehicle_position_orientation, task_tool};

    case 2
        % Level 1: Horizontal Attitude Safety | Level 2: Position+Orientation Task Task | Level 3: Tool Task
        move_vehicle_tasks = {task_horizontal_attitude, task_vehicle_position_orientation, task_tool};

    case 3.1
        % Level 1 : Minimum Altitude Safety | Level 2: Horizontal Attitude Safety | Level 3: Position+Orientation Task Task | Level 4: Tool Task
        move_vehicle_tasks = {task_minimum_altitude, task_horizontal_attitude, task_vehicle_position_orientation, task_tool};

    case 3.2
        % Level 1 : Minimum Altitude Safety | Level 2: Horizontal Attitude Safety | Level 3: Position+Orientation Task Task | Level 4: Tool Task
        move_vehicle_tasks = {task_minimum_altitude, task_horizontal_attitude, task_vehicle_position_orientation, task_tool};

    case 4
        % ACTION-1:
        % Level 1 : Minimum Altitude Safety | Level 2: Horizontal Attitude Safety | Level 3: Position+Orientation Task
        safe_navigation_tasks = {task_minimum_altitude, task_horizontal_attitude, task_vehicle_position_orientation};

        % ACTION-2:
        % Level 1: Landing Altitude | Level 2: Horizontal Attitude Safety | Level 3: Position Task
        landing_tasks = {task_landing, task_horizontal_attitude, task_vehicle_position};

        % List all tasks across all actions in their global priority
        unified_tasks_list = {task_minimum_altitude, task_landing, task_horizontal_attitude, task_vehicle_position_orientation, task_vehicle_position};

    otherwise
        % Level 1: Tool Task
        move_vehicle_tasks = {task_tool};
end

% Register task stack with ActionManager
actionManager = ActionManager(robotModel);
if exercise_number ~= 4
    actionManager.addAction("move_vehicle", move_vehicle_tasks);
    actionManager.setCurrentAction("move_vehicle");
    actionManager.setUnifiedTasksList('');
else
    actionManager.addAction("move_vehicle", safe_navigation_tasks);
    actionManager.addAction("landing_vehicle", landing_tasks);
    actionManager.setCurrentAction("move_vehicle");
    actionManager.setUnifiedTasksList(unified_tasks_list);

end

% Set logger task set
if exercise_number ~=4
    task_set = move_vehicle_tasks;
else
    task_set = unified_tasks_list;
end

%% Set Initial Vehicle Pose Exercise 1.1, 1.2, & 3 share same initial position far from seafloor)
if exercise_number == 2
    robotModel.eta = [10.5, 35.5, -36, -pi/3, pi/3, pi/2]'; % [x, y, z, roll, pitch, yaw]
    %robotModel.eta = [15, 40, -30, -pi/2, pi/2, pi/2]'; % TEST
elseif exercise_number == 4
    robotModel.eta = [48.5, 11.5, -33, 0, 0, pi/2]'; % [x, y, z, roll, pitch, yaw]
else
    robotModel.eta = [10.5, 35.5, -36, 0, 0, pi/2]'; % [x, y, z, roll, pitch, yaw]
    %robotModel.eta = [10.5, 35.5, -38, 0, 0, pi/2]';  % TEST for exercise 3
end

%% Set Goal Poses based on Selected Exercise/Situation
w_arm_goal_position = [12.2025, 37.3748, -39.8860]';
w_arm_goal_orientation = [0, pi, pi/2]';

if exercise_number == 3.1
    % Exercise 3.1 (Situation 1): Goal too close to seafloor
    w_vehicle_goal_position = [12.2025, 37.3748, -39.8860]';
    w_vehicle_goal_orientation = [0, 0, pi/2]';

elseif exercise_number == 1.1
    w_vehicle_goal_position = [10.5, 37.5, -38]';
    w_vehicle_goal_orientation = [0, 0, 0]';

elseif exercise_number == 4
    w_vehicle_goal_position = [50, -12.5, -33]';
    w_vehicle_goal_orientation = [0, 0, 0]';

else
    % Exercise number = 1.2, 2, 3.2
    w_vehicle_goal_position = [10.5, 37.5, -38]';
    w_vehicle_goal_orientation = [0, 0, pi/2]';
    %w_vehicle_goal_orientation = [0, 0, 0]';          % TEST for exercise 1.2
    %w_vehicle_goal_orientation = [pi/3, pi/3, pi/2]'; % TEST for exercise 1.2
end

% Store the goals as homogeneous transforms in the shared model.
robotModel.setGoal(w_arm_goal_position, w_arm_goal_orientation, w_vehicle_goal_position, w_vehicle_goal_orientation);

% Preallocate one column for the initial state plus all integration steps.
logger = SimulationLogger(ceil(endTime/dt)+1, robotModel, task_set);

%% Run the closed-loop kinematic simulation
tic

threshold = 0.2;           % Threshold for position/orientation error [m, rad]
landing_triggered = false; % Boolean flag to ensure one-shot action switch
% isLanded = false;            % Boolean to understand if the vehicle is landed

for step = 1:sim.maxSteps
    % Read the newest sensor sample. If none is available, the interface keeps the previous altitude value.
    robotModel.altitude = unity.receiveAltitude(robotModel);

    % Update every task and solve the current strict-priority hierarchy.
    [v_nu, q_dot] = actionManager.computeICAT(robotModel);

    % Integrate arm and vehicle velocities, then refresh all transforms.
    sim.step(v_nu, q_dot);

    % Send the state after integration so the viewer displays the new sample.
    unity.send(robotModel);

    % Store state, task references and activations at the current sample.
    logger.update(sim.time, sim.loopCounter);

    % Print a compact status update approximately once per simulated second.
    if mod(sim.loopCounter, round(1 / sim.dt)) == 0
        % Print simulation time and altitude
        fprintf('\nt = %.2f s\n', sim.time);
        fprintf('alt = %.2f m\n', robotModel.altitude);

        % Extract vehicle position (m) and orientation (rad)
        pos_vehicle = robotModel.eta(1:3);
        rpy_rad_vehicle = robotModel.eta(4:6);

        rpy_deg_vehicle = rad2deg(rpy_rad_vehicle);
        rpy_deg_goal = rad2deg(w_vehicle_goal_orientation);


        % Print simulation vehicle position and orientation
        fprintf('actual Pos: [%.2f, %.2f, %.2f] m | actual RPY: [%.2f°, %.2f°, %.2f°]\n', ...
            pos_vehicle(1), pos_vehicle(2), pos_vehicle(3), ...
            rpy_deg_vehicle(1), rpy_deg_vehicle(2), rpy_deg_vehicle(3));
        fprintf('goal Pos: [%.2f, %.2f, %.2f] m | goal RPY: [%.2f°, %.2f°, %.2f°]\n', ...
            w_vehicle_goal_position(1), w_vehicle_goal_position(2), w_vehicle_goal_position(3), ...
            rpy_deg_goal(1), rpy_deg_goal(2), rpy_deg_goal(3));

        % Distance and orientation errors to target setpoint
        dist_err = norm(pos_vehicle - w_vehicle_goal_position);
        orient_err = norm(rpy_rad_vehicle - w_vehicle_goal_orientation);

        % One-shot trigger for landing action
        if ~landing_triggered && dist_err < threshold && orient_err < threshold && exercise_number == 4
            fprintf('\n---> Switching action from "move_vehicle" to "landing_vehicle" at t = %.2f s <---\n\n', sim.time);
            actionManager.setCurrentAction("landing_vehicle");
            landing_triggered = true; % Latch set to true: condition will never run again!

            w_vehicle_goal_position(3) = pos_vehicle(3) - robotModel.altitude; % Set the goal altitude position equal to the sea floor
            robotModel.setGoal(w_arm_goal_position, w_arm_goal_orientation, w_vehicle_goal_position, w_vehicle_goal_orientation);
        end

        if robotModel.altitude <= 0.01 %&& isLanded == false
            fprintf("Landing procedure complete \n");
        end
    end

    % Busy-wait until one sample period has elapsed when real-time playback is desired.
    % Remove this call to execute the simulation as fast as possible.
    SlowdownToRealtime(dt);
end

%% Review results and release communication resources
logger.plotAll();

% Explicit deletion closes UDP sockets before the script terminates.
delete(unity);
