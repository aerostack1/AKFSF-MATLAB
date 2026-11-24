classdef LKFAnswer < filters.KalmanFilterBase
    % ------------------------------------------------------------------------------- %
    % Advanced Kalman Filtering and Sensor Fusion Course - Linear Kalman Filter
    %
    % ####### ANSWER FILE #######
    %
    % Usage:
    % -Select this filter with run_car_sim(profile, 'lkf_answer') or filters.create('lkf_answer').
    %  (MATLAB port of kalmanfilter_lkf_answer.cpp. Indices are 1-based: state(1) = X, ... state(4) = VY.)

    % -------------------------------------------------- %
    % YOU CAN USE AND MODIFY THESE CONSTANTS HERE
    properties
        INIT_ON_FIRST_PREDICTION = false;
        INIT_POS_STD = 0;
        INIT_VEL_STD = 15;
        ACCEL_STD = 0.1;
        GPS_POS_STD = 3.0;
    end
    % -------------------------------------------------- %

    methods
        function predictionStep(obj, gyro, dt) %#ok<INUSL>
            % The LKF does not use the gyro (C++: predictionStep(gyro, dt) calls predictionStep(dt))
            if ~obj.isInitialised() && obj.INIT_ON_FIRST_PREDICTION
                % Implement the State Vector and Covariance Matrix Initialisation in the
                % section below if you want to initialise the filter WITHOUT waiting for
                % the first measurement to occur. Make sure you call the setState() /
                % setCovariance() functions once you have generated the initial conditions.
                % Hint: Assume the state vector has the form [X,Y,VX,VY].
                % Hint: You can use the constants: INIT_POS_STD, INIT_VEL_STD
                % ----------------------------------------------------------------------- %
                % ENTER YOUR CODE HERE
                    state = zeros(4, 1);
                    cov = zeros(4, 4);

                    % Assume the initial position is (X,Y) = (0,0) m
                    % Assume the initial velocity is 5 m/s at 45 degrees (VX,VY) = (5*cos(45deg),5*sin(45deg)) m/s
                    state(:) = [0; 0; 5.0 * cos(pi / 4); 5.0 * sin(pi / 4)];

                    cov(1, 1) = obj.INIT_POS_STD * obj.INIT_POS_STD;
                    cov(2, 2) = obj.INIT_POS_STD * obj.INIT_POS_STD;
                    cov(3, 3) = obj.INIT_VEL_STD * obj.INIT_VEL_STD;
                    cov(4, 4) = obj.INIT_VEL_STD * obj.INIT_VEL_STD;

                    obj.setState(state);
                    obj.setCovariance(cov);
                % ----------------------------------------------------------------------- %
            end

            if obj.isInitialised()
                state = obj.getState();
                cov = obj.getCovariance();

                % Implement The Kalman Filter Prediction Step for the system in the
                % section below.
                % Hint: You can use the constants: ACCEL_STD
                % ----------------------------------------------------------------------- %
                % ENTER YOUR CODE HERE

                F = [1, 0, dt, 0;
                     0, 1, 0, dt;
                     0, 0, 1, 0;
                     0, 0, 0, 1];

                Q = zeros(2, 2);
                Q(1, 1) = obj.ACCEL_STD * obj.ACCEL_STD;
                Q(2, 2) = obj.ACCEL_STD * obj.ACCEL_STD;

                L = [0.5 * dt * dt, 0;
                     0, 0.5 * dt * dt;
                     dt, 0;
                     0, dt];

                state = F * state;
                cov = F * cov * F' + L * Q * L';

                % ----------------------------------------------------------------------- %

                obj.setState(state);
                obj.setCovariance(cov);
            end
        end

        function handleGPSMeasurement(obj, meas)
            if obj.isInitialised()
                state = obj.getState();
                cov = obj.getCovariance();

                % Implement The Kalman Filter Update Step for the GPS Measurements in the
                % section below.
                % Hint: Assume that the GPS sensor has a 3m (1 sigma) position uncertainty.
                % Hint: You can use the constants: GPS_POS_STD
                % ----------------------------------------------------------------------- %
                % ENTER YOUR CODE HERE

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

                % ----------------------------------------------------------------------- %

                obj.setState(state);
                obj.setCovariance(cov);
            else
                % Implement the State Vector and Covariance Matrix Initialisation in the
                % section below. Make sure you call the setState/setCovariance functions
                % once you have generated the initial conditions.
                % Hint: Assume the state vector has the form [X,Y,VX,VY].
                % Hint: You can use the constants: GPS_POS_STD, INIT_VEL_STD
                % ----------------------------------------------------------------------- %
                % ENTER YOUR CODE HERE
                    state = zeros(4, 1);
                    cov = zeros(4, 4);

                    state(1) = meas.x;
                    state(2) = meas.y;
                    cov(1, 1) = obj.GPS_POS_STD * obj.GPS_POS_STD;
                    cov(2, 2) = obj.GPS_POS_STD * obj.GPS_POS_STD;
                    cov(3, 3) = obj.INIT_VEL_STD * obj.INIT_VEL_STD;
                    cov(4, 4) = obj.INIT_VEL_STD * obj.INIT_VEL_STD;

                    obj.setState(state);
                    obj.setCovariance(cov);
                % ----------------------------------------------------------------------- %
            end
        end

        function vs = getVehicleState(obj)
            if obj.isInitialised()
                state = obj.getState(); % STATE VECTOR [X,Y,VX,VY]
                psi = atan2(state(4), state(3));
                V = sqrt(state(3) * state(3) + state(4) * state(4));
                vs = car.vehicleState(state(1), state(2), psi, V);
            else
                vs = car.vehicleState();
            end
        end

        function handleLidarMeasurements(obj, dataset, map) %#ok<INUSD>
        end
        function handleLidarMeasurement(obj, meas, map) %#ok<INUSD>
        end
    end
end
