classdef TaskJointLimits < Task
    %TASKJOINTLIMITS Seven-dimensional inequality task keeping arm joints within [jlmin, jlmax].

    properties
        robot                   % PandaArm whose joint limits are protected.
        armID = ""              % "left" or "right"; selects the columns in the 14-DOF control vector.
        activationBuffer = 0.05 % Safety interval [rad] inside jlmin/jlmax where smooth activation occurs.
        feedbackGain = 1        % Proportional gain [1/s].
    end

    methods
        
        %TASKJOINTLIMITS Construct a joint limits safety task for one side of the bimanual system.
        %
        % Inputs:
        %   robot - PandaArm controlled by this task.
        %   armID - String scalar equal to "left" or "right"; determines whether columns 1:7 or 8:14 of obj.J are active.
        function obj = TaskJointLimits(robot, armID)
            obj.robot = robot;
            obj.armID = armID;
        end

        %UPDATEREFERENCE Compute 7x1 joint velocity reference rate vector xdotbar.
        %
        % Inputs:
        %   None
        %
        % Outputs:
        %   None. Updates obj.xdotbar as a 7x1 reference rate vector [rad/s].
        function updateReference(obj)
            % Current joint position [7x1]
            q = obj.robot.q;

            % Target boundary setpoints
            qstar_min = obj.robot.jlmin + obj.activationBuffer;
            qstar_max = obj.robot.jlmax - obj.activationBuffer;

            % Positive rate when below lowerThreshold; negative rate when above upperThreshold
            lowerError = max(qstar_min - q, 0);
            upperError = min(qstar_max - q, 0);
            obj.xdotbar = obj.feedbackGain * (lowerError + upperError);
        end

        %UPDATEJACOBIAN Build the [7x14] joint limit Jacobian matrix.
        %
        % Inputs:
        %   None
        %
        % Outputs:
        %   None. Updates obj.J, a [7x14] matrix ordered as [seven left joints, seven right joints].
        function updateJacobian(obj)
            if obj.armID == "left"
                obj.J = [eye(7), zeros(7, 7)];
            else
                obj.J = [zeros(7, 7), eye(7)];
            end
        end

        %UPDATEACTIVATION Evaluate continuous sigmoidal activation function for each joint.
        %
        % Inputs:
        %   None 
        %
        % Outputs:
        %   None. Sets obj.A to a [7x7] diagonal activation matrix with diagonal entries in [0, 1].
        function updateActivation(obj)
            % Current joint position [7x1]
            q = obj.robot.q;

            jlmin = obj.robot.jlmin;
            jlmax = obj.robot.jlmax;
            a = zeros(7, 1);

            for i = 1:7
                aLow  = DecreasingBellShapedFunction(jlmin(i), jlmin(i) + obj.activationBuffer, 0, 1, q(i));
                aHigh = IncreasingBellShapedFunction(jlmax(i) - obj.activationBuffer, jlmax(i), 0, 1, q(i));
                a(i) = max(aLow, aHigh);
            end
            obj.A = diag(a);
        end
    end
end