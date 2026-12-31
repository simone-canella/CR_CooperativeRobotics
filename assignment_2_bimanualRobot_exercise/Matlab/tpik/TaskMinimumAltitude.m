classdef TaskMinimumAltitude < Task
    %TASKMINIMUMALTITUDE Inequality task keeping one Panda tool above a minimum table altitude.

    properties
        arm                        % PandaArm whose tool pose and Jacobian define this task.
        armID = ""                 % "left" or "right"; selects the Jacobian columns in the bimanual control vector.
        feedbackGain = 1           % Proportional gain converting Cartesian altitude error into velocity reference [1/s].
        minimumAltitude = 0.15     % Minimum allowed altitude [m]
        delta = 0.01               % Altitude buffer zone threshold [m]
    end

    methods

        %TASKMINIMUMALTITUDE Construct a minimum altitude safety task for one side of the bimanual system.
        %
        % Inputs:
        %   arm - PandaArm controlled by this task.
        %   armID - String scalar equal to "left" or "right"; determines whether arm.wJt occupies columns 1:7 or 8:14 of obj.J.
        function obj = TaskMinimumAltitude(arm, armID)
            obj.arm = arm;
            obj.armID = armID;
        end

        %UPDATEREFERENCE Compute scalar altitude reference rate xdotbar.
        %
        % Inputs:
        %   None
        %
        % Outputs:
        %   None. Updates obj.xdotbar as a scalar reference rate [m/s].
        function updateReference(obj)
            % Read vertical height from tool tip frame wTt (not flange wTe)
            currentToolAltitude = obj.arm.wTt(3, 4);

            % Target boundary setpoint: z_star = h_min + delta
            z_star = obj.minimumAltitude + obj.delta;

            % Proportional feedback rate driving the tool height back toward the safe buffer zone setpoint
            if currentToolAltitude < z_star
                obj.xdotbar = obj.feedbackGain * (z_star - currentToolAltitude);
            else
                obj.xdotbar = 0;
            end
        end

        %UPDATEJACOBIAN Build the [1x14] altitude rate Jacobian row vector.
        %
        % Inputs:
        %   None
        %
        % Outputs:
        %   None. Updates obj.J, a [1x14] matrix ordered as [seven left joints, seven right joints].
        function updateJacobian(obj)
            % Extract Row 6 (linear z-velocity v_z) from the 6x7 geometric tool Jacobian
            J_z = obj.arm.wJt(6, :);

            if obj.armID == "left"
                obj.J = [J_z, zeros(1, 7)];
            else
                obj.J = [zeros(1, 7), J_z];
            end
        end

        %UPDATEACTIVATION Evaluate continuous sigmoidal activation function.
        %
        % Inputs:
        %   None 
        %
        % Outputs:
        %   None. Sets obj.A to scalar activation a(z) in [0, 1].
        function updateActivation(obj)
            currentToolAltitude = obj.arm.wTt(3, 4);

            xmin = obj.minimumAltitude;              % Violated threshold h_min (a = 1)
            xmax = obj.minimumAltitude + obj.delta;  % Safe threshold h_star (a = 0)

            % Smooth sigmoidal transition in buffer zone (xmin, xmax)
            a = DecreasingBellShapedFunction(xmin, xmax, 0, 1, currentToolAltitude);
            obj.A = a;
        end
    end
end