classdef TaskVehiclePositionOrientation < Task
    %TASKVEHICLEPOSITIONORIENTATION six-dimensional (6DOF) Cartesian position and orientation control task for the UVMS vehicle.
    %
    % The task drives the vehicle frame wTv toward the vehicle_goal frame wTvg.
    % Both frames are expressed relative to the world, so the resulting error, reference velocity and Jacobian use a consistent world-frame representation.
    %
    % Task dimension m = 6. Permanently active equality task (A = I_6x6).

    properties
        feedbackGain = 0.5        % Proportional feedback gain lambda [1/s].
        maxAngularVelocity = 0.2  % Upper bound on reference angular velocity vector magnitude [rad/s].
        maxLinearVelocity = 0.5   % Upper bound on reference linear velocity vector magnitude [m/s].
    end

    methods
        %UPDATEREFERENCE Build bounded 6D Cartesian feedback velocity reference vector xdotbar.        
        %
        % Input:
        %   robot - UvmsModel with current vehicle transform robot.wTv and desired vehicle_goal transform robot.wTgv.
        %
        % Output:
        %   None. Updates obj.xdotbar as a [6x1] vector ordered as [angular; linear] velocity in world frame.
        function updateReference(obj, robot)

            % Linear position error in world frame <w>
            linear_error = robot.wTgv(1:3, 4) - robot.wTv(1:3, 4);
            v_ref = Saturate(obj.feedbackGain * linear_error, obj.maxLinearVelocity);

            % Angular orientation error in world frame <w> using rotation error matrix
            wRv  = robot.wTv(1:3, 1:3);
            wRgv = robot.wTgv(1:3, 1:3);

            % Extract versor orientation error [3x1] in world frame
            eo = VersorLemma(wRv, wRgv); 
            w_ref = Saturate(obj.feedbackGain * eo, obj.maxAngularVelocity);
            
            % Stack [3x1 angular; 3x1 linear] to match Jacobian row order
            obj.xdotbar = [w_ref; v_ref];

        end

        %UPDATEJACOBIAN Build the vehicle Jacobian for vehicle motion.
        %
        % Input:
        %   robot - UvmsModel providing q (joint positions [rad]) and the transforms vTb, vTe, vTt and eTt.
        %
        % Output:
        %   None. Updates obj.J, a [6x13] matrix with columns ordered as [seven arm joints, six vehicle velocities]. Rows follow the [angular, linear] convention used by obj.xdotbar.
        function updateJacobian(obj, robot)

            % Rotation matrix mapping vehicle body linear velocity <v> to world frame <w>
            wRv = robot.wTv(1:3, 1:3);

            % Block 1 (Rows 1:3 -> Angular velocity xdot_angular):
            % - Arm joints do not rotate the vehicle base origin [3x7]
            % - Vehicle body linear velocity does not rotate the vehicle base [3x3]
            % - Vehicle body angular velocity is rotated to world frame via wRv [3x3]
            J_angular = [zeros(3, 7), zeros(3, 3), wRv];

            % Block 2 (Rows 4:6 -> Linear velocity xdot_linear):
            % - Arm joints do not translate the vehicle base origin [3x7]
            % - Vehicle body linear velocity is rotated to world frame via wRv [3x3]
            % - Rotation around vehicle origin Ov does not translate Ov [3x3]
            J_linear  = [zeros(3, 7), wRv, zeros(3, 3)];

            % Assemble full [6 x 13] task Jacobian matrix
            obj.J = [J_angular; J_linear];

        end

        %UPDATEACTIVATION Keep all Cartesian components fully active.
        %
        % Input:
        %   robot - UvmsModel (unused; retained for the common Task API).
        %
        % Output:
        %   None. Sets obj.A to the [6x6] identity matrix.
        function updateActivation(obj, robot)

            % Permanently active equality task (6x6 Identity Matrix)
            obj.A = eye(6);
        end
    end
end
