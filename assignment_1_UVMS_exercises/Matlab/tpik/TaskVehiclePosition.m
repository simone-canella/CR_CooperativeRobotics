classdef TaskVehiclePosition < Task
    %TASKVEHICLEPOSITION Three-dimensional (3DOF) Cartesian position control task for the UVMS vehicle.
    %
    % The task drives the vehicle frame wTv toward the vehicle_goal frame wTvg.
    % Both frames are expressed relative to the world, so the resulting error, reference velocity and Jacobian use a consistent world-frame representation.
    %
    % Task dimension m = 3. Permanently active equality task (A = I_3x3).

    properties
        feedbackGain = 0.5        % Proportional feedback gain lambda [1/s].
        maxLinearVelocity = 0.5   % Upper bound on reference velocity vector magnitude [m/s].
    end

    methods
        %UPDATEREFERENCE Build bounded linear velocity reference vector xdotbar.
        %
        % Input:
        %   robot - UvmsModel with current vehicle transform robot.wTv and desired vehicle_goal transform robot.wTgv.
        %
        % Output:
        %   None. Updates obj.xdotbar as a [3x1] vector ordered as [linear] velocity in world frame.
        function updateReference(obj, robot)

            % Compute 3D linear position tracking error in world frame <w>
            linearError = robot.wTgv(1:3, 4) - robot.wTv(1:3, 4);

            % Compute the proportional feedback reference rate/velocity (R^3)
            obj.xdotbar = obj.feedbackGain*linearError;

            % Saturate reference velocity vector while preserving spatial direction
            obj.xdotbar(1:3) = Saturate(obj.xdotbar(1:3), obj.maxLinearVelocity);

        end

        %UPDATEJACOBIAN Build the vehicle Jacobian for vehicle motion.
        %
        % Input:
        %   robot - UvmsModel providing q (joint positions [rad]) and the transforms vTb, vTe, vTt and eTt.
        %
        % Output:
        %   None. Updates obj.J, a [3x13] matrix with columns ordered as [seven arm joints, six vehicle velocities]. Rows follow the [linear] convention used by obj.xdotbar.
        function updateJacobian(obj, robot)

            % Rotation matrix mapping vehicle body linear velocity <v> to world frame <w>
            wRv = robot.wTv(1:3, 1:3);

            % Columns 1:7  -> Arm joint velocities q_dot (do not translate vehicle origin Ov)
            arm_joints_contribution = zeros(3, 7);

            % Columns 8:10 -> Vehicle body linear velocities v_nu(1:3) rotated into world frame
            vehicle_linear_velocity_contribution = wRv;

            
            % Columns 11:13 -> Vehicle body angular rates v_nu(4:6) (do not translate vehicle origin Ov)
            vehicle_angular_velocity_contribution = zeros(3, 3);

            % Assemble [3 x 13] task Jacobian
            obj.J = [arm_joints_contribution, vehicle_linear_velocity_contribution, vehicle_angular_velocity_contribution];

        end

        %UPDATEACTIVATION Keep all Cartesian components fully active.
        %
        % Input:
        %   robot - UvmsModel (unused; retained for the common Task API).
        %
        % Output:
        %   None. Sets obj.A to the [3x3] identity matrix.
        function updateActivation(obj, robot)

            % Permanently active equality task (3x3 Identity Matrix)
            obj.A = eye(3);
        end
    end
end
