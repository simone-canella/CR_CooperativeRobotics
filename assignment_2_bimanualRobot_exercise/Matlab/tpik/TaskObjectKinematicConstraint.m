classdef TaskObjectKinematicConstraint < Task
    %TASKOBJECTKINEMATICCONSTRAINT Enforce rigid kinematic coupling between arms.
    % Prevents internal stresses, bending, or slipping by requiring the spatial
    % velocity of the object computed from the left arm to equal the spatial
    % velocity computed from the right arm: v_o_left - v_o_right = 0.

    properties
        leftArm    % Reference to left PandaArm instance
        rightArm   % Reference to right PandaArm instance
    end

    methods
        %TASKOBJECTKINEMATICCONSTRAINT Construct rigid coupling constraint task.
        %
        % Inputs:
        %   leftArm  - PandaArm instance for left arm
        %   rightArm - PandaArm instance for right arm
        function obj = TaskObjectKinematicConstraint(leftArm, rightArm)
            obj.leftArm  = leftArm;
            obj.rightArm = rightArm;

            % Preallocate solver output property dimensions
            obj.J       = zeros(6, 14);
            obj.A       = eye(6);
            obj.xdotbar = zeros(6, 1);
        end

        %UPDATEREFERENCE Set zero spatial velocity difference reference rate.
        %
        % Inputs:
        %   None
        %
        % Outputs:
        %   None. Updates obj.xdotbar to a [6x1] zero vector [rad/s; m/s].
        function updateReference(obj)
            % Rigid coupling requires zero relative velocity difference
            obj.xdotbar = zeros(6, 1);
        end

        %UPDATEJACOBIAN Construct the [6x14] constraint Jacobian matrix.
        %
        % Inputs:
        %   None
        %
        % Outputs:
        %   None. Updates obj.J, a [6x14] matrix mapping 14 joint rates to relative velocity.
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

            % Difference bimanual system constraint Jacobian matrix [6x14]
            obj.J = [J_o_left, -J_o_right];
        end

        %UPDATEACTIVATION Set identity activation matrix for 6D equality constraint.
        %
        % Inputs:
        %   None
        %
        % Outputs:
        %   None. Sets obj.A to a [6x6] identity matrix (permanently active).
        function updateActivation(obj)
            % Physical equality constraint remains fully active (6x6 identity matrix)
            obj.A = eye(6);
        end
    end
end