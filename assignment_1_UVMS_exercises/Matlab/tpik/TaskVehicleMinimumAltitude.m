classdef TaskVehicleMinimumAltitude < Task
    %TASKVEHICLEMINIMUMALTITUDE 1-DOF vehicle minimum altitude safety task.
    %
    % This safety inequality task prevents seafloor collision by keeping
    % vehicle altitude h >= h_min (h_min = 3.0 m).
    %
    % Task dimension m = 1. Active inequality task with sigmoidal activation.

    properties
        feedbackGain = 0.5       % Proportional feedback gain lambda [1/s].
        h_min = 1.0              % Minimum allowed altitude threshold [m].
        delta = 0.5              % Buffer zone width [m] (h_star = h_min + delta = 4.0 m).
    end

    methods
        %UPDATEREFERENCE Compute scalar altitude reference rate xdotbar.
        %
        % Inputs:
        %   robot - UvmsModel containing current altitude measurement robot.altitude.
        %
        % Outputs:
        %   None. Updates obj.xdotbar as a scalar reference rate [m/s].
        function updateReference(obj, robot)

            % Robot altitude from sensor/unity
            h = robot.altitude;

            % fallback for NaN/empty
            if isnan(h) || isempty(h)
                h = 10.0;
            end

            % Target boundary setpoint: h_star = h_min + delta
            h_star = obj.h_min + obj.delta;

            % Exponential feedback rate driving tilt toward boundary theta_star: xdotbar = lambda * (theta_star - theta)
            obj.xdotbar = obj.feedbackGain * (h_star - h);
        end

        %UPDATEJACOBIAN Build the [1x13] altitude rate Jacobian row vector.
        %
        % Inputs:
        %   robot - UvmsModel containing current vehicle pose wTv.
        %
        % Outputs:
        %   None. Updates obj.J, a [1x13] matrix ordered as [seven arm joints, six vehicle velocities].
        function updateJacobian(obj, robot)

            % World vertical unit vector kw = [0, 0, 1]' projected into vehicle body frame: v_kw = vRw * w_kw
            kw = [0, 0, 1];             % 1x3 represents the vertical direction along the world $z$-axis in the world frame <w>.
            vRw = robot.wTv(1:3, 1:3);  % 3x3 transforms vectors from the world frame <w> into the vehicle body frame <v>
            wRv = vRw';                 % 3x3 transforms vectors from the vehicle body frame <v> into the world frame <w>

            v_kw = kw * wRv; % 1x3

            % Assemble [1 x 13] task Jacobian:
            % - Columns 1:7  -> Arm joints q_dot [1x7] (zeros)
            % - Columns 8:10 -> Vehicle linear velocity [1x3] (zeros)
            % - Columns 11:13 -> Vehicle angular velocity in body frame [1x3] (v_n')
            obj.J = [zeros(1, 7), v_kw, zeros(1, 3)];
        end

        %UPDATEACTIVATION Evaluate continuous sigmoidal activation function.
        %
        % Inputs:
        %   robot - UvmsModel providing current altitude measurement.
        %
        % Outputs:
        %   None. Sets obj.A to scalar activation a(h) in [0, 1].
        function updateActivation(obj, robot)

            % Robot altitude from sensor/unity
            h = robot.altitude;

            % fallback for NaN/empty
            if isnan(h) || isempty(h)
                h = 10.0;
            end

            xmin = obj.h_min;              % Violated threshold h_min (a = 1)
            xmax = obj.h_min + obj.delta;  % Safe threshold h_star (a = 0)

            % Smooth sigmoidal transition in buffer zone (xmin, xmax)
            a = DecreasingBellShapedFunction(xmin, xmax, 0, 1, h);
            obj.A = a;
        end
    end
end