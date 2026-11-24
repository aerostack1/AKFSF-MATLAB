classdef UKFStudent < filters.KalmanFilterBase
    % ------------------------------------------------------------------------------- %
    % Advanced Kalman Filtering and Sensor Fusion Course - Unscented Kalman Filter
    %
    % ####### STUDENT FILE #######
    %
    % Usage:
    % -Select this filter with run_car_sim(profile, 'ukf_student') or filters.create('ukf_student').
    %  (MATLAB port of kalmanfilter_ukf_student.cpp. Indices are 1-based: state = [PX; PY; PSI; V].
    %   Sigma points are stored as the COLUMNS of a matrix and the weights as a row vector,
    %   instead of the C++ std::vector<VectorXd> / std::vector<double>.)

    % ----------------------------------------------------------------------- %
    % YOU CAN USE AND MODIFY THESE CONSTANTS HERE
    properties
        ACCEL_STD = 0.05;
        GYRO_STD = 0.01 / 180.0 * pi;
        INIT_VEL_STD = 2;
        INIT_PSI_STD = 5.0 / 180.0 * pi;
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

            % ----------------------------------------------------------------------- %
        end

        function weights = generateSigmaWeights(obj, numStates) %#ok<INUSD>
            % Returns a 1 x (2n+1) row vector
            weights = zeros(1, 0);

            % ----------------------------------------------------------------------- %
            % ENTER YOUR CODE HERE

            % ----------------------------------------------------------------------- %
        end

        function z_hat = lidarMeasurementModel(obj, aug_state, beaconX, beaconY) %#ok<INUSD>
            z_hat = zeros(2, 1);

            % ----------------------------------------------------------------------- %
            % ENTER YOUR CODE HERE

            % ----------------------------------------------------------------------- %
        end

        function new_state = vehicleProcessModel(obj, aug_state, psi_dot, dt) %#ok<INUSD>
            new_state = zeros(4, 1);

            % ----------------------------------------------------------------------- %
            % ENTER YOUR CODE HERE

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
                % You may modify this initialisation routine if you can think of a more
                % robust and accuracy way of initialising the filter.
                % ----------------------------------------------------------------------- %
                % YOU ARE FREE TO MODIFY THE FOLLOWING CODE HERE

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

                % ----------------------------------------------------------------------- %
            end
        end
    end
end
