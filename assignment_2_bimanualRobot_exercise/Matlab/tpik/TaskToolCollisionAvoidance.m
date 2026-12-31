classdef TaskToolCollisionAvoidance < Task
    %TASKTOOLCOLLISIONAVOIDANCE Inequality task keeping two Panda tools at a minimum clearance distance.

    properties
        leftArm                    % PandaArm whose tool pose and Jacobian define the left side of this task.
        rightArm                   % PandaArm whose tool pose and Jacobian define the right side of this task.
        feedbackGain = 1           % Proportional gain converting separation distance error into velocity reference [1/s].
        minimumDistance = 0.06     % Minimum allowed separation distance d_min [m]
        delta = 0.04               % Separation buffer zone threshold [m] (d_star = d_min + delta = 0.10 m)
    end

    methods

        %TASKTOOLCOLLISIONAVOIDANCE Construct a tool collision avoidance safety task for the bimanual system.
        %
        % Inputs:
        %   leftArm     - PandaArm controlled on the left side of this task.
        %   rightArm    - PandaArm controlled on the right side of this task.
        %   minDistance - Optional minimum allowed separation distance [m].
        %   delta       - Optional buffer zone width [m].
        function obj = TaskToolCollisionAvoidance(leftArm, rightArm, minDistance, delta)
            obj.leftArm  = leftArm;
            obj.rightArm = rightArm;

            if nargin >= 3 && ~isempty(minDistance)
                obj.minimumDistance = minDistance;
            end
            if nargin >= 4 && ~isempty(delta)
                obj.delta = delta;
            end
        end

        %UPDATEREFERENCE Compute scalar distance reference rate xdotbar.
        %
        % Inputs:
        %   None
        %
        % Outputs:
        %   None. Updates obj.xdotbar as a scalar reference rate [m/s].
        function updateReference(obj)
            % Read tool tip positions in world frame
            p_left  = obj.leftArm.wTt(1:3, 4);
            p_right = obj.rightArm.wTt(1:3, 4);

            % Current inter-tool Euclidean distance
            currentDistance = norm(p_left - p_right);

            % Target boundary setpoint: d_star = d_min + delta
            d_star = obj.minimumDistance + obj.delta;

            % Proportional feedback rate driving the inter-tool distance back toward the safe buffer zone setpoint
            if currentDistance < d_star
                obj.xdotbar = obj.feedbackGain * (d_star - currentDistance);
            else
                obj.xdotbar = 0;
            end
        end

        %UPDATEJACOBIAN Build the [1x14] separation rate Jacobian row vector.
        %
        % Inputs:
        %   None
        %
        % Outputs:
        %   None. Updates obj.J, a [1x14] matrix ordered as [seven left joints, seven right joints].
        function updateJacobian(obj)
            % Read tool tip positions in world frame
            p_left  = obj.leftArm.wTt(1:3, 4);
            p_right = obj.rightArm.wTt(1:3, 4);

            diffVec = p_left - p_right;
            d = norm(diffVec);

            % Unit vector pointing from right tool to left tool
            if d > 1e-6
                u = diffVec / d;
            else
                u = [1; 0; 0];
            end

            % Extract Rows 4 to 6 (linear z/y/x velocity) from 6x7 geometric tool Jacobians
            J_v_left  = obj.leftArm.wJt(4:6, :);
            J_v_right = obj.rightArm.wJt(4:6, :);

            % Combine into full 1x14 bimanual Jacobian row vector
            obj.J = [u' * J_v_left, -u' * J_v_right];
        end

        %UPDATEACTIVATION Evaluate continuous sigmoidal activation function.
        %
        % Inputs:
        %   None
        %
        % Outputs:
        %   None. Sets obj.A to scalar activation a(d) in [0, 1].
        function updateActivation(obj)
            p_left  = obj.leftArm.wTt(1:3, 4);
            p_right = obj.rightArm.wTt(1:3, 4);
            currentDistance = norm(p_left - p_right);

            xmin = obj.minimumDistance;              % Violated threshold d_min (a = 1)
            xmax = obj.minimumDistance + obj.delta;  % Safe threshold d_star (a = 0)

            % Smooth sigmoidal transition in buffer zone (xmin, xmax)
            a = DecreasingBellShapedFunction(xmin, xmax, 0, 1, currentDistance);
            obj.A = a;
        end
    end
end