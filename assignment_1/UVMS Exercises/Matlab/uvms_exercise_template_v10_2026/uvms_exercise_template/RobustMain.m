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
endTime  = 50;

% UvmsModel owns state and kinematics; UvmsSim updates that shared handle.
robotModel = UvmsModel();
sim = UvmsSim(dt, robotModel, endTime);

% Unity is used only as viewer/sensor endpoint; it is not the simulator.
unity = UnityInterface("127.0.0.1");

%% Set the number of the exercise
exercise_number = 1.0;

%% Define vehicle position task and priority stack% The first cell is the highest-priority task. Add safety tasks before the action objective when extending this exercise (for example, joint limits).
if(exercise_number == 1.0)
    task_vehicle_position = TaskVehiclePositionOrientation();
    move_vehicle_tasks = {task_vehicle_position};
end

% Register and select the "move_vehicle" action; the task order still defines strict priority within each action.
actionManager = ActionManager(robotModel);
if(exercise_number == 1.0)
    actionManager.addAction("move_vehicle", move_vehicle_tasks);
    actionManager.setCurrentAction("move_vehicle");
end

% The logger monitors the tasks belonging to the action selected above.
if(exercise_number == 1.0)
    task_set = move_vehicle_tasks;
end

%% Set Initial Vehicle Pose
if(exercise_number == 1.0)
    robotModel.eta = [10.5, 35.5, -36, -pi/6, pi/6, pi/2]'; % [6x1] vehicle initial pose [x y z roll pitch yaw]' in world.
end

%% Set Target Poses
% Positions are in metres and orientations are [roll pitch yaw] in radians. Both poses are expressed in the inertial/world frame.
if(exercise_number == 1.0)
    w_arm_goal_position = [12.2025, 37.3748, -39.8860]';
    w_arm_goal_orientation = [0, pi, pi/2];


    w_vehicle_goal_position = [10.5, 37.5, -38]';
    w_vehicle_goal_orientation = [0, 0, 0]';
end

% Store the goals as homogeneous transforms in the shared model.
robotModel.setGoal(w_arm_goal_position, w_arm_goal_orientation, w_vehicle_goal_position, w_vehicle_goal_orientation);

% Preallocate one column for the initial state plus all integration steps.
logger = SimulationLogger(ceil(endTime/dt)+1, robotModel, task_set);

%% Run the closed-loop kinematic simulation
tic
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
        fprintf('t = %.2f s\n', sim.time);
        fprintf('alt = %.2f m\n', robotModel.altitude);

        % Extract vehicle position (m) and orientation (rad)
        pos_vehicle = robotModel.eta(1:3);
        rpy_rad_vehicle = robotModel.eta(4:6);
        pos_goal = robotModel.vehicleGoalPosition;
        rpy_rad_goal = robotModel.wRgv;

        rpy_deg_vehicle = rad2deg(rpy_rad_vehicle);
        rpy_deg_goal = rad2deg(rpy_rad_goal);


        % Print simulation vehicle position and orientation
        fprintf('actual Pos: [%.2f, %.2f, %.2f] m | actual RPY: [%.2f°, %.2f°, %.2f°]\n', ...
            pos_vehicle(1), pos_vehicle(2), pos_vehicle(3), ...
            rpy_deg_vehicle(1), rpy_deg_vehicle(2), rpy_deg_vehicle(3));
        fprintf('goal Pos: [%.2f, %.2f, %.2f] m | goal RPY: [%.2f°, %.2f°, %.2f°]\n\n', ...
            pos_goal(1), pos_goal(2), pos_goal(3), ...
            rpy_deg_goal(1), rpy_deg_goal(2), rpy_deg_goal(3));
    end

    % Busy-wait until one sample period has elapsed when real-time playback is desired.
    % Remove this call to execute the simulation as fast as possible.
    SlowdownToRealtime(dt);
end

%% Review results and release communication resources
logger.plotAll();

% Explicit deletion closes UDP sockets before the script terminates.
delete(unity);
