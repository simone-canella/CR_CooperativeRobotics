classdef TaskMoveObject < Task
    %TASKMOVEOBJECT 6D equality task driving a shared rigid object to a target pose wTog.
    % Controls both arms simultaneously across the full 14-DOF bimanual system.

    properties
        leftArm           % PandaArm instance for left side
        rightArm          % PandaArm instance for right side
        feedbackGain = 1  % Proportional feedback gain [1/s]
    end

    methods

        %TASKMOVEOBJECT Construct a cooperative task to move object.
        %
        % Inputs:
        %   leftArm  - PandaArm instance for left side
        %   rightArm - PandaArm instance for right side
        function obj = TaskMoveObject(leftArm, rightArm)
            obj.leftArm = leftArm;
            obj.rightArm = rightArm;

            % Preallocate default dimensions for the solver properties
            obj.J = zeros(6, 14);
            obj.A = eye(6);
            obj.xdotbar = zeros(6, 1);
        end

        %UPDATEREFERENCE Compute 6x1 spatial object velocity reference rate vector xdotbar.
        %
        % Inputs:
        %   None
        %
        % Outputs:
        %   None. Updates obj.xdotbar as a 6x1 column vector [angular; linear] [rad/s; m/s].
        function updateReference(obj)
            % Extract current and target 4x4 object poses from the left arm handle
            wTo  = obj.leftArm.wTo;   % Current object pose in world frame
            wTog = obj.leftArm.wTog;  % Target object pose in world frame

            % Compute 3x1 angular versor error and 3x1 linear position error
            [angularError, linearError] = CartesianError(wTog, wTo);

            % Stack vertically into a 6x1 column vector scaled by proportional gain
            obj.xdotbar = obj.feedbackGain * [angularError; linearError];
        end

        %UPDATEJACOBIAN Construct the [6x14] bimanual object task Jacobian matrix.
        %
        % Inputs:
        %   None
        %
        % Outputs:
        %   None. Updates obj.J, a [6x14] matrix mapping 14 joint rates to object spatial velocity.
        function updateJacobian(obj)
            p_o       = obj.leftArm.wTo(1:3, 4);   % Object center position
            p_t_left  = obj.leftArm.wTt(1:3, 4);   % Left tool position
            p_t_right = obj.rightArm.wTt(1:3, 4);  % Right tool position

            r_left  = p_o - p_t_left;   % Vector offset from left tool to object center
            r_right = p_o - p_t_right;  % Vector offset from right tool to object center

            % Lever arm transformations mapping tool spatial velocity to object spatial velocity
            L_left  = [eye(3), zeros(3); -skew(r_left),  eye(3)];
            L_right = [eye(3), zeros(3); -skew(r_right), eye(3)];

            % Individual arm Jacobians mapped to object center
            J_o_left  = L_left  * obj.leftArm.wJt;
            J_o_right = L_right * obj.rightArm.wJt;

            % Averaged bimanual system Jacobian matrix [6x14]
            obj.J = [0.5 * J_o_left, 0.5 * J_o_right];
        end

        %UPDATEACTIVATION Set identity activation matrix for 6D equality task.
        %
        % Inputs:
        %   None 
        %
        % Outputs:
        %   None. Sets obj.A to a [6x6] identity matrix (permanently active).
        function updateActivation(obj)
            % 6D equality task remains fully active (6x6 identity matrix)
            obj.A = eye(6);
        end
    end
end