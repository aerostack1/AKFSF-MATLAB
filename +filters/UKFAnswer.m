classdef UKFAnswer < filters.KalmanFilterBase
    % ------------------------------------------------------------------------------- %
    % Advanced Kalman Filtering and Sensor Fusion Course - Unscented Kalman Filter
    %
    % ####### ANSWER FILE #######
    %
    % Usage:
    % -Select this filter with run_car_sim(profile, 'ukf_answer') or filters.create('ukf_answer').
    %  (MATLAB port of kalmanfilter_ukf_answer.cpp. Indices are 1-based: state = [PX; PY; PSI; V].
    %   Sigma points are stored as the COLUMNS of a matrix and the weights as a row vector,
    %   instead of the C++ std::vector<VectorXd> / std::vector<double>.)

    % ----------------------------------------------------------------------- %
    % YOU CAN USE AND MODIFY THESE CONSTANTS HERE
    properties
        ACCEL_STD = 1.0;
        GYRO_STD = 0.01 / 180.0 * pi;
        INIT_VEL_STD = 10.0;
        INIT_PSI_STD = 45.0 / 180.0 * pi;
        GPS_POS_STD = 3.0;
        LIDAR_RANGE_STD = 3.0;
        LIDAR_THETA_STD = 0.02;
    end
    % ----------------------------------------------------------------------- %

    methods
        % ----------------------------------------------------------------------- %
        % USEFUL HELPER FUNCTIONS
        function state = normaliseState(obj, state) %#ok<INUSL>
            state(3) = util.wrapAngle(state(3));
        end

        function meas = normaliseLidarMeasurement(obj, meas) %#ok<INUSL>
            meas(2) = util.wrapAngle(meas(2));
        end

        function sigmaPoints = generateSigmaPoints(obj, state, cov) %#ok<INUSD>
            % Returns an n x (2n+1) matrix, one sigma point per column
            sigmaPoints = zeros(numel(state), 0);

            % ----------------------------------------------------------------------- %
            % ENTER YOUR CODE HERE

            numStates = numel(state);
            lambda = 3.0 - numStates;
            sqrtCov = filters.choleskyLower(cov);
            sigmaPoints = zeros(numStates, 2 * numStates + 1);
            sigmaPoints(:, 1) = state;
            for iState = 1:numStates
                sigmaPoints(:, 2 * iState) = state + sqrt(lambda + numStates) * sqrtCov(:, iState);
                sigmaPoints(:, 2 * iState + 1) = state - sqrt(lambda + numStates) * sqrtCov(:, iState);
            end

            % ----------------------------------------------------------------------- %
        end

        function weights = generateSigmaWeights(obj, numStates) %#ok<INUSD>
            % Returns a 1 x (2n+1) row vector
            weights = zeros(1, 0);

            % ----------------------------------------------------------------------- %
            % ENTER YOUR CODE HERE

            lambda = 3.0 - numStates;
            w0 = lambda / (lambda + numStates);
            wi = 0.5 / (numStates + lambda);
            weights = [w0, repmat(wi, 1, 2 * numStates)];

            % ----------------------------------------------------------------------- %
        end

        function z_hat = lidarMeasurementModel(obj, aug_state, beaconX, beaconY) %#ok<INUSD>
            z_hat = zeros(2, 1);

            % ----------------------------------------------------------------------- %
            % ENTER YOUR CODE HERE

            x = aug_state(1);
            y = aug_state(2);
            psi = aug_state(3); %#ok<NASGU>
            range_noise = aug_state(5);
            theta_noise = aug_state(6);

            delta_x = beaconX - x;
            delta_y = beaconY - y;
            zhat_range = sqrt(delta_x * delta_x + delta_y * delta_y) + range_noise;
            zhat_theta = atan2(delta_y, delta_x) - aug_state(3) + theta_noise;
            z_hat = [zhat_range; zhat_theta];

            % ----------------------------------------------------------------------- %
        end

        function new_state = vehicleProcessModel(obj, aug_state, psi_dot, dt) %#ok<INUSD>
            new_state = zeros(4, 1);

            % ----------------------------------------------------------------------- %
            % ENTER YOUR CODE HERE

            x = aug_state(1);
            y = aug_state(2);
            psi = aug_state(3);
            V = aug_state(4);
            psi_dot_noise = aug_state(5);
            accel_noise = aug_state(6);

            x_new = x + dt * V * cos(psi);
            y_new = y + dt * V * sin(psi);
            psi_new = psi + dt * (psi_dot + psi_dot_noise);
            V_new = V + dt * accel_noise;
            new_state = [x_new; y_new; psi_new; V_new];

            % ----------------------------------------------------------------------- %
        end
        % ----------------------------------------------------------------------- %

        function handleLidarMeasurement(obj, meas, map)
            if obj.isInitialised()
                state = obj.getState();
                cov = obj.getCovariance();

                % Implement The Kalman Filter Update Step for the Lidar Measurements in the
                % section below.
                % HINT: Use the normaliseState() and normaliseLidarMeasurement() functions
                % to always keep angle values within correct range.
                % HINT: Do not normalise during sigma point calculation!
                % HINT: You can use the constants: LIDAR_RANGE_STD, LIDAR_THETA_STD
                % HINT: The mapped-matched beacon position can be accessed by the variables
                % map_beacon.x and map_beacon.y
                % ----------------------------------------------------------------------- %
                % ENTER YOUR CODE HERE

                map_beacon = map.getBeaconWithId(meas.id); % Match Beacon with built in Data Association Id
                if meas.id ~= -1 && map_beacon.id ~= -1 % Check that we have a valid beacon match
                    % Generate Measurement Vector
                    z = [meas.range; meas.theta];

                    % Generate Measurement Model Noise Covariance Matrix
                    R = zeros(2, 2);
                    R(1, 1) = obj.LIDAR_RANGE_STD * obj.LIDAR_RANGE_STD;
                    R(2, 2) = obj.LIDAR_THETA_STD * obj.LIDAR_THETA_STD;

                    % Augment the State Vector with Noise States
                    n_x = numel(state);
                    n_v = 2;
                    n_z = 2;
                    n_aug = n_x + n_v;
                    x_aug = zeros(n_aug, 1);
                    P_aug = zeros(n_aug, n_aug);
                    x_aug(1:n_x) = state;
                    P_aug(1:n_x, 1:n_x) = cov;
                    P_aug(n_x + 1:end, n_x + 1:end) = R;

                    % Generate Augmented Sigma Points
                    sigma_points = obj.generateSigmaPoints(x_aug, P_aug);
                    sigma_weights = obj.generateSigmaWeights(n_aug);

                    % Measurement Model Augmented Sigma Points
                    n_sig = size(sigma_points, 2);
                    z_sig = zeros(n_z, n_sig);
                    for i = 1:n_sig
                        z_sig(:, i) = obj.lidarMeasurementModel(sigma_points(:, i), map_beacon.x, map_beacon.y);
                    end

                    % Calculate Measurement Mean
                    z_mean = zeros(n_z, 1);
                    for i = 1:n_sig
                        z_mean = z_mean + sigma_weights(i) * z_sig(:, i);
                    end

                    % Calculate Innovation Covariance
                    Py = zeros(n_z, n_z);
                    for i = 1:n_sig
                        diff = obj.normaliseLidarMeasurement(z_sig(:, i) - z_mean);
                        Py = Py + sigma_weights(i) * (diff * diff');
                    end

                    % Calculate Cross Covariance
                    % (as in the C++ answer, only the first 2*n_x+1 sigma points are summed; the
                    %  remaining noise-only points have zero state deviation so the result is the same)
                    Pxy = zeros(n_x, n_z);
                    for i = 1:2 * n_x + 1
                        x_diff = obj.normaliseState(sigma_points(1:n_x, i) - state);
                        z_diff = obj.normaliseLidarMeasurement(z_sig(:, i) - z_mean);
                        Pxy = Pxy + sigma_weights(i) * (x_diff * z_diff');
                    end

                    K = Pxy / Py;
                    y = obj.normaliseLidarMeasurement(z - z_mean);
                    state = state + K * y;
                    cov = cov - K * Py * K';
                end
                % ----------------------------------------------------------------------- %

                obj.setState(state);
                obj.setCovariance(cov);
            end
        end

        function predictionStep(obj, gyro, dt)
            if obj.isInitialised()
                state = obj.getState();
                cov = obj.getCovariance();

                % Implement The Kalman Filter Prediction Step for the system in the
                % section below.
                % HINT: Assume the state vector has the form [PX, PY, PSI, V].
                % HINT: Use the Gyroscope measurement as an input into the prediction step.
                % HINT: You can use the constants: ACCEL_STD, GYRO_STD
                % HINT: Use the normaliseState() function to always keep angle values within correct range.
                % HINT: Do NOT normalise during sigma point calculation!
                % ----------------------------------------------------------------------- %
                % ENTER YOUR CODE HERE

                % Generate Q Matrix
                Q = zeros(2, 2);
                Q(1, 1) = obj.GYRO_STD * obj.GYRO_STD;
                Q(2, 2) = obj.ACCEL_STD * obj.ACCEL_STD;

                % Augment the State Vector with Noise States
                n_x = numel(state);
                n_w = 2;
                n_aug = n_x + n_w;
                x_aug = zeros(n_aug, 1);
                P_aug = zeros(n_aug, n_aug);
                x_aug(1:n_x) = state;
                P_aug(1:n_x, 1:n_x) = cov;
                P_aug(n_x + 1:end, n_x + 1:end) = Q;

                % Generate Augmented Sigma Points
                sigma_points = obj.generateSigmaPoints(x_aug, P_aug);
                sigma_weights = obj.generateSigmaWeights(n_aug);

                % Predict Augmented Sigma Points
                n_sig = size(sigma_points, 2);
                sigma_points_predict = zeros(n_x, n_sig);
                for i = 1:n_sig
                    sigma_points_predict(:, i) = obj.vehicleProcessModel(sigma_points(:, i), gyro.psi_dot, dt);
                end

                % Calculate Mean
                state = zeros(n_x, 1);
                for i = 1:n_sig
                    state = state + sigma_weights(i) * sigma_points_predict(:, i);
                end
                state = obj.normaliseState(state);

                % Calculate Covariance
                cov = zeros(n_x, n_x);
                for i = 1:n_sig
                    diff = obj.normaliseState(sigma_points_predict(:, i) - state);
                    cov = cov + sigma_weights(i) * (diff * diff');
                end

                % ----------------------------------------------------------------------- %

                obj.setState(state);
                obj.setCovariance(cov);
            end
        end

        function handleGPSMeasurement(obj, meas)
            % All this code is the same as the LKF as the measurement model is linear
            % so the UKF update state would just produce the same result.
            if obj.isInitialised()
                state = obj.getState();
                cov = obj.getCovariance();

                z = [meas.x; meas.y];
                H = [1, 0, 0, 0;
                     0, 1, 0, 0];
                R = zeros(2, 2);
                R(1, 1) = obj.GPS_POS_STD * obj.GPS_POS_STD;
                R(2, 2) = obj.GPS_POS_STD * obj.GPS_POS_STD;

                z_hat = H * state;
                y = z - z_hat;
                S = H * cov * H' + R;
                K = cov * H' / S;

                state = state + K * y;
                cov = (eye(4) - K * H) * cov;

                obj.setState(state);
                obj.setCovariance(cov);
            else
                state = zeros(4, 1);
                cov = zeros(4, 4);

                state(1) = meas.x;
                state(2) = meas.y;
                cov(1, 1) = obj.GPS_POS_STD * obj.GPS_POS_STD;
                cov(2, 2) = obj.GPS_POS_STD * obj.GPS_POS_STD;
                cov(3, 3) = obj.INIT_PSI_STD * obj.INIT_PSI_STD;
                cov(4, 4) = obj.INIT_VEL_STD * obj.INIT_VEL_STD;

                obj.setState(state);
                obj.setCovariance(cov);
            end
        end
    end
end
