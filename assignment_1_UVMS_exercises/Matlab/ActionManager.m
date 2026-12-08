classdef ActionManager < handle
    %ACTIONMANAGER Store actions and solve the active task-priority stack.
    %
    % An action is represented by a cell array of Task objects. The order in
    % the cell array defines strict priority: element 1 has the highest priority,
    % and each following task uses only the motion left available by the tasks above it.
    %
    % The solver uses the UVMS system velocity convention:
    %   ydot = [q_dot; v_nu]
    %
    % where q_dot contains the arm joint velocities and v_nu contains the vehicle velocities expressed in the vehicle frame. Their dimensions are obtained from the robot model when the manager is constructed.

    properties (Access = private)
        actions                              % Dictionary: action name -> prioritized task stack.
        currentActionName (1,1) string = ""  % Name of the active action.
        previousActionName (1,1) string = "" % Name of the previous active action.
        unifiedTaskList = {}                 % Master list of all tasks across actions in global priority.
        elapsedTransitionTime = 0            % Elapsed time t since switching action [s].
        durationTransitionTime = 3.0         % Transition window duration [s].
        dt = 0.005;                          % Controller sample time [s].

        dofArm           % Number of manipulator degrees of freedom.
        dofVehicle       % Number of vehicle velocity degrees of freedom.
        dof              % Total dimension of ydot = [q_dot; v_nu].
        satMin           % [dof x 1] original lower system-velocity limits.
        satMax           % [dof x 1] original upper system-velocity limits.
    end

    properties (Constant, Access = private)
        % The residual damping objective is generated internally rather than represented by a Task, so its regularization parameters live here.
        residualLambda = 1e-4
        residualThreshold = 0.01
        residualGain = 10
    end

    methods
        %ACTIONMANAGER Construct an empty action library for a UVMS model.
        %
        % Input:
        %   robot - UvmsModel whose arm and vehicle dimensions and velocity limits define the system velocity vector handled by this manager.
        %
        % Output:
        %   obj - Initialized ActionManager with no active action.
        function obj = ActionManager(robot)

            obj.actions = configureDictionary("string", "cell");
            obj.dofArm = numel(robot.q);
            obj.dofVehicle = numel(robot.v_nu);
            obj.dof = obj.dofArm + obj.dofVehicle;

            armMax = robot.q_dot_max(:);
            vehicleMax = robot.v_nu_max(:);
            if numel(armMax) ~= obj.dofArm || numel(vehicleMax) ~= obj.dofVehicle || any(~isfinite([armMax; vehicleMax])) || any([armMax; vehicleMax] < 0)
                error('ActionManager:InvalidVelocityLimits', 'q_dot_max and v_nu_max must contain one finite, non-negative limit for each arm and vehicle velocity.');
            end
            obj.satMax = [armMax; vehicleMax];
            obj.satMin = -obj.satMax;
        end

        %ADDACTION Register a prioritized task stack under a unique name.
        %
        % Inputs:
        %   actionName - Non-empty string scalar used to identify the action in subsequent calls.
        %   taskStack - 1-by-N cell array of Task objects, ordered from highest to lowest priority.
        %
        % Output:
        %   None. This method updates obj.actions in place.
        function addAction(obj, actionName, taskStack)

            actionName = string(actionName);

            if ~isscalar(actionName) || ismissing(actionName) || strlength(strtrim(actionName)) == 0
                error('ActionManager:InvalidActionName', 'Action name must be a non-empty string scalar.');
            end

            actionName = strtrim(actionName);

            if ~iscell(taskStack) || isempty(taskStack) || ~all(cellfun(@(task) isa(task, 'Task'), taskStack))
                error('ActionManager:InvalidTaskStack', 'Task stack must be a non-empty cell array of Task objects.');
            end

            if isKey(obj.actions, actionName)
                error('ActionManager:DuplicateAction', 'An action named "%s" is already registered.', actionName);
            end

            % Dictionary values have cell type; the outer cell stores the complete task stack as the single value associated with the key.
            obj.actions(actionName) = {taskStack};
        end

        %SETUNIFIEDTASKSLIST Register the global unified task list.
        %
        % Inputs:
        %   taskList - 1-by-N cell array of Task objects, ordered by global priority.
        %   duration - (Optional) Transition window duration in seconds (default: 3.0 s).
        % Output:
        %   None.
        function setUnifiedTasksList(obj, taskList, duration)
            if nargin >= 3
                obj.durationTransitionTime = duration;
            end
            obj.unifiedTaskList = taskList;
        end

        %SETCURRENTACTION Select an action by name.
        %
        % Input:
        %   actionName - String scalar previously passed to addAction.
        %
        % Output:
        %   None. This method updates obj.currentActionName in place.
        function setCurrentAction(obj, actionName)

            actionName = string(actionName);

            if ~isscalar(actionName) || ismissing(actionName) || strlength(strtrim(actionName)) == 0
                error('ActionManager:InvalidActionName', 'Action name must be a non-empty string scalar.');
            end
            actionName = strtrim(actionName);

            if ~isKey(obj.actions, actionName)
                error('ActionManager:UnknownAction', 'No action named "%s" has been registered.', actionName);
            end

            % Modify the previous action
            obj.previousActionName = obj.currentActionName;

            % Set the current action
            obj.currentActionName = actionName;

            % Reset the elapsed transition time
            obj.elapsedTransitionTime = 0;
        end

        %COMPUTEICAT Compute arm and vehicle velocity references.
        %
        % Input:
        %   robot - UvmsModel containing the current state, transforms, goals and sensor data used by the active tasks.
        %
        % Outputs:
        %   v_nu - [dofVehicle x 1] vehicle velocity expressed in the vehicle frame.
        %   q_dot - [dofArm x 1] manipulator joint velocity [rad/s].
        %
        % Each task first updates its reference rate xdotbar, Jacobian J and activation matrix A. The iCAT recursion then processes the tasks in priority order while preserving higher-priority motion.
        function [v_nu, q_dot] = computeICAT(obj, robot)
            if obj.currentActionName == ""
                error('ActionManager:NoActiveAction', 'Select an action before calling computeICAT.');
            end

            % Update transition time
            obj.elapsedTransitionTime = obj.elapsedTransitionTime + obj.dt;

            % Retrieve task arrays for previous and current action
            currentTasks = obj.actions{obj.currentActionName};

            if obj.previousActionName ~= ""
                previousTasks = obj.actions{obj.previousActionName};
            else
                previousTasks = {};
            end

            % Select active task list (Unified list if provided, otherwise single action stack)
            if isempty(obj.unifiedTaskList)
                tasks = obj.actions{obj.currentActionName};
            else
                tasks = obj.unifiedTaskList;
            end

            % Refresh all configuration-dependent task quantities before the stack is inverted. A task may use robot state in all three calls.
            for i = 1:length(tasks)
                tasks{i}.updateReference(robot);
                tasks{i}.updateJacobian(robot);
                tasks{i}.updateActivation(robot);
            end

            % Initialize solver variables: start with zero commanded velocity, the full system motion space and the original velocity bounds. Each priority consumes part of the available velocity range.
            ydotbar = zeros(obj.dof,1);
            Qp = eye(obj.dof);
            satMinRemaining = obj.satMin;
            satMaxRemaining = obj.satMax;
            K = eye(obj.dof); % Neutral control-space weighting required by the current iCAT interface.

            % Process tasks in priority order
            for i = 1:length(tasks)
                % IF there is only one action
                if isempty(obj.unifiedTaskList)
                    A_effective = tasks{i}.A;

                % ELSE Compute action transition activation
                else
                    xmin = 0;
                    xmax = obj.durationTransitionTime;
                    ymin = 0;
                    ymax = 1;
                    val  = obj.elapsedTransitionTime;

                    % Check membership using handle equality on cell arrays
                    inPreviousAction = ~isempty(previousTasks) && any(cellfun(@(t) t == tasks{i}, previousTasks));
                    inCurrentAction  = ~isempty(currentTasks)  && any(cellfun(@(t) t == tasks{i}, currentTasks));

                    if inPreviousAction && ~inCurrentAction
                        a_p = DecreasingBellShapedFunction(xmin, xmax, ymin, ymax, val);
                    elseif ~inPreviousAction && inCurrentAction
                        a_p = IncreasingBellShapedFunction(xmin, xmax, ymin, ymax, val);
                    elseif inPreviousAction && inCurrentAction
                        a_p = 1;
                    else
                        a_p = 0;
                    end

                    A_effective = tasks{i}.A * a_p;
                end

                [Qp, ydotbar, ~, ~, ~, satMinRemaining, satMaxRemaining] = iCAT_task(A_effective, tasks{i}.J, Qp, ydotbar, tasks{i}.xdotbar, tasks{i}.lambda, tasks{i}.threshold, tasks{i}.gain, satMinRemaining, satMaxRemaining, obj.satMin, obj.satMax, K);
            end

            % Residual damping task: use any residual degrees of freedom to drive the system velocity toward zero. As the last-priority task, this cannot alter motion already assigned to higher-priority objectives and must respect the velocity range left by the preceding tasks.
            [~, ydotbar] = iCAT_task(eye(obj.dof), eye(obj.dof), Qp, ydotbar, zeros(obj.dof,1), obj.residualLambda, obj.residualThreshold, obj.residualGain, satMinRemaining, satMaxRemaining, obj.satMin, obj.satMax, K);

            %Partition output velocities: split ydotbar using the same ordering used to build every task Jacobian: arm joints first, then the vehicle twist.
            q_dot = ydotbar(1:obj.dofArm);
            v_nu = ydotbar(obj.dofArm+1:obj.dof);
        end
    end
end
