classdef EKFAnswer < filters.KalmanFilterBase
    % ------------------------------------------------------------------------------- %
    % Advanced Kalman Filtering and Sensor Fusion Course - Extended Kalman Filter
    %
    % ####### ANSWER FILE #######
    %
    % Usage:
    % -Select this filter with run_car_sim(profile, 'ekf_answer') or filters.create('ekf_answer').
    %  (MATLAB port of kalmanfilter_ekf_answer.cpp. Indices are 1-based: state = [PX; PY; PSI; V].)

    % -------------------------------------------------- %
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
    % -------------------------------------------------- %

    methods
        function handleLidarMeasurement(obj, meas, map)
            if obj.isInitialised()
                state = obj.getState();
                cov = obj.getCovariance();

                % Implement The Kalman Filter Update Step for the Lidar Measurements in the
                % section below.
                % HINT: use the util.wrapAngle() function on angular values to always keep angle
                % values within correct range, otherwise strange angle effects might be seen.
                % HINT: You can use the constants: LIDAR_RANGE_STD, LIDAR_THETA_STD
                % HINT: The mapped-matched beacon position can be accessed by the variables
                % map_beacon.x and map_beacon.y
                % ----------------------------------------------------------------------- %
                % ENTER YOUR CODE HERE

                map_beacon = map.getBeaconWithId(meas.id); % Match Beacon with built in Data Association Id
                if meas.id ~= -1 && map_beacon.id ~= -1
                    % Measurement Vector
                    z = [meas.range; meas.theta];

                    % Predicted Measurement Vector (Measurement Model)
                    delta_x = map_beacon.x - state(1);
                    delta_y = map_beacon.y - state(2);
                    zhat_range = sqrt(delta_x * delta_x + delta_y * delta_y);
                    zhat_theta = util.wrapAngle(atan2(delta_y, delta_x) - state(3));
                    z_hat = [zhat_range; zhat_theta];

                    % Measurement Model Sensitivity Matrix
                    H = [-delta_x / zhat_range, -delta_y / zhat_range, 0, 0;
                         delta_y / zhat_range / zhat_range, -delta_x / zhat_range / zhat_range, -1, 0];

                    % Generate Measurement Model Noise Covariance Matrix
                    R = zeros(2, 2);
                    R(1, 1) = obj.LIDAR_RANGE_STD * obj.LIDAR_RANGE_STD;
                    R(2, 2) = obj.LIDAR_THETA_STD * obj.LIDAR_THETA_STD;

                    y = z - z_hat;
                    S = H * cov * H' + R;
                    K = cov * H' / S;

                    y(2) = util.wrapAngle(y(2)); % Wrap the Heading Innovation

                    state = state + K * y;
                    cov = (eye(4) - K * H) * cov;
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
                % HINT: use the util.wrapAngle() function on angular values to always keep angle
                % values within correct range, otherwise strange angle effects might be seen.
                % ----------------------------------------------------------------------- %
                % ENTER YOUR CODE HERE

                x = state(1);
                y = state(2);
                psi = state(3);
                V = state(4);

                % Update State
                x_new = x + dt * V * cos(psi);
                y_new = y + dt * V * sin(psi);
                psi_new = util.wrapAngle(psi + dt * gyro.psi_dot);
                V_new = V;
                state = [x_new; y_new; psi_new; V_new];

                % Generate F Matrix
                F = [1, 0, -dt * V * sin(psi), dt * cos(psi);
                     0, 1, dt * V * cos(psi), dt * sin(psi);
                     0, 0, 1, 0;
                     0, 0, 0, 1];

                % Generate Q Matrix
                Q = zeros(4, 4);
                Q(3, 3) = dt * dt * obj.GYRO_STD * obj.GYRO_STD;
                Q(4, 4) = dt * dt * obj.ACCEL_STD * obj.ACCEL_STD;

                cov = F * cov * F' + Q;

                % ----------------------------------------------------------------------- %

                obj.setState(state);
                obj.setCovariance(cov);
            end
        end

        function handleGPSMeasurement(obj, meas)
            % All this code is the same as the LKF as the measurement model is linear
            % so the EKF update state would just produce the same result.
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
