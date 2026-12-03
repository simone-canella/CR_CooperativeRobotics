classdef TaskVehicleHorizontalAttitude < Task
    %TASKVEHICLEHORIZONTALATTITUDE 1-DOF vehicle horizontal attitude safety control task.
    %
    % This safety inequality task maintains vehicle horizontal stability by keeping
    % its vertical body axis kv aligned with the world vertical axis kw = [0,0,1]'
    % within a maximum misalignment threshold (theta <= theta_max = 0.2 rad).
    %
    % Task dimension m = 1. Active inequality task with sigmoidal activation.

    properties
        feedbackGain = 0.5       % Proportional feedback gain lambda [1/s].
        theta_max = 0.1          % Maximum allowed tilt misalignment angle [rad].
        delta = 0.05             % Buffer zone width [rad] (theta_star = theta_max - delta).
    end

    methods
        %UPDATEREFERENCE Compute scalar tilt reference rate xdotbar.
        %
        % Inputs:
        %   robot - UvmsModel containing current vehicle pose wTv.
        %
        % Outputs:
        %   None. Updates obj.xdotbar as a scalar reference rate [rad/s].
        function updateReference(obj, robot)

            % World vertical axis kw = [0, 0, 1]' and vehicle vertical axis kv in world frame
            w_kw = [0; 0; 1];
            w_kv = robot.wTv(1:3, 3);

            % Misalignment vector via Reduced Versor Lemma: rho = theta * n
            rho = ReducedVersorLemma(w_kw, w_kv);
            theta = norm(rho);

            % Boundary setpoint: theta_star = theta_max - delta
            theta_star = obj.theta_max - obj.delta;

            % Exponential feedback rate driving tilt toward boundary theta_star: xdotbar = lambda * (theta_star - theta)
            obj.xdotbar = obj.feedbackGain * (theta_star - theta);
        end

        %UPDATEJACOBIAN Build the [1x13] tilt rate Jacobian row vector.
        %
        % Inputs:
        %   robot - UvmsModel containing current vehicle pose wTv.
        %
        % Outputs:
        %   None. Updates obj.J, a [1x13] matrix ordered as [seven arm joints, six vehicle velocities].
        function updateJacobian(obj, robot)

            % World vertical axis kw = [0, 0, 1]' and vehicle vertical axis kv in world frame
            w_kw = [0; 0; 1];
            w_kv = robot.wTv(1:3, 3);

            % Misalignment vector via Reduced Versor Lemma: rho = theta * n
            rho = ReducedVersorLemma(w_kw, w_kv);
            theta = norm(rho);

            % Extract unit rotation axis in world frame
            if theta > 1e-6
                w_n = rho / theta;
            else
                w_n = [0; 0; 0];
            end

            % Project unit rotation axis into vehicle body frame: v_n = vRw * w_n
            vRw = robot.wTv(1:3, 1:3)';
            v_n = vRw * w_n;

            % Assemble [1 x 13] task Jacobian:
            % - Columns 1:7  -> Arm joints q_dot [1x7] (zeros)
            % - Columns 8:10 -> Vehicle linear velocity [1x3] (zeros)
            % - Columns 11:13 -> Vehicle angular velocity in body frame [1x3] (v_n')
            obj.J = [zeros(1, 7), zeros(1, 3), v_n'];
        end

        %UPDATEACTIVATION Evaluate continuous sigmoidal activation function.
        %
        % Inputs:
        %   robot - UvmsModel providing current vehicle pose wTv.
        %
        % Outputs:
        %   None. Sets obj.A to scalar activation a(theta) in [0, 1].
        function updateActivation(obj, robot)

            % World vertical axis kw = [0, 0, 1]' and vehicle vertical axis kv in world frame
            w_kw = [0; 0; 1];
            w_kv = robot.wTv(1:3, 3);

            % Misalignment vector via Reduced Versor Lemma: rho = theta * n
            theta = norm(ReducedVersorLemma(w_kw, w_kv));

            xmin = obj.theta_max - obj.delta; % Safe threshold theta_star (a = 0)
            xmax = obj.theta_max;             % Violated threshold theta_max (a = 1)

            % Smooth sigmoidal transition in buffer zone (xmin, xmax)
            a = IncreasingBellShapedFunction(xmin, xmax, 0, 1, theta);
            obj.A = a;
        end
    end
end