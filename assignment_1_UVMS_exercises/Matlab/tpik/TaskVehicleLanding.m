classdef TaskVehicleLanding < Task
    %TASKVEHICLELANDING 1-DOF vehicle landing task.
    %
    % This equality task drives the vehicle to the seafloor (h = 0)
    %
    % Task dimension m = 1. Permanently active equality task (A = I_1x1).

    properties
        feedbackGain = 0.5  % Proportional feedback gain lambda [1/s].
        isLanded = false    % Boolean to check if the vehicle is landed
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

            % Target boundary setpoint: h_star = 0
            h_star = 0;

            % Altitude error: altitude_error = 0 -h = -h < 0
            altitude_error = h_star - h;


            if h <= 0.01
                obj.isLanded = true;
            end

            if obj.isLanded == false
                % Exponential feedback rate driving altitude toward setpoint h_star: xdotbar = lambda * (theta_star - theta)
                obj.xdotbar = obj.feedbackGain * (altitude_error);

            else
                obj.xdotbar = 0.0;
            end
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

        %UPDATEACTIVATION Keep all Cartesian components fully active.
        %
        % Input:
        %   robot - UvmsModel (unused; retained for the common Task API).
        %
        % Output:
        %   None. Sets obj.A to the [1x1] identity matrix.
        function updateActivation(obj, robot)

            % Permanently active equality task (1x1 Identity Matrix)
            obj.A = eye(1);
        end
    end
end