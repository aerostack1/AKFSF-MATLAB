classdef KalmanFilter < filters.KalmanFilterBase
    % ------------------------------------------------------------------------------- %
    % Advanced Kalman Filtering and Sensor Fusion Course - Linear Kalman Filter
    %
    % ####### WORKING FILE (port of kalmanfilter.cpp) #######
    %
    % Usage:
    % -This is the default filter ('kalmanfilter'). It started as a copy of LKFStudent.m (like kalmanfilter.cpp)
    %  with INIT_VEL_STD = 15 and ACCEL_STD = 0.1 already set. Edit it here, or pass another filter name
    %  to run_car_sim instead of copying files over each other as the C++ project did.
    %  (MATLAB port of kalmanfilter_lkf_student.cpp. Indices are 1-based: state(1) = X, ... state(4) = VY.)

    % -------------------------------------------------- %
    % YOU CAN USE AND MODIFY THESE CONSTANTS HERE
    properties
        INIT_ON_FIRST_PREDICTION = true;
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


                % ----------------------------------------------------------------------- %

                obj.setState(state);
                obj.setCovariance(cov);
            end
        end

        function handleGPSMeasurement(obj, meas) %#ok<INUSD>
            if obj.isInitialised()
                state = obj.getState();
                cov = obj.getCovariance();

                % Implement The Kalman Filter Update Step for the GPS Measurements in the
                % section below.
                % Hint: Assume that the GPS sensor has a 3m (1 sigma) position uncertainty.
                % Hint: You can use the constants: GPS_POS_STD
                % ----------------------------------------------------------------------- %
                % ENTER YOUR CODE HERE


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
