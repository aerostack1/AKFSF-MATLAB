classdef KalmanFilterBase < handle
    % KALMANFILTERBASE  Common interface for the 2D car filters (KalmanFilterBase / KalmanFilter in kalmanfilter.h).
    %
    % Every filter class (filters.LKFStudent, filters.EKFAnswer, ...) derives from this and overrides
    % the methods below. The simulation calls, in this order each time step:
    %   predictionStep(gyro, dt)                gyro.psi_dot (rad/s) at 10 Hz
    %   handleGPSMeasurement(gps)               gps.x, gps.y (m) at 1 Hz
    %   handleLidarMeasurements(lidar, map)     struct array .range (m) .theta (rad) .id (0-based, -1 = unknown)
    % and reads back getVehicleState() and getVehicleStatePositionCovariance().
    %
    % Use getState()/setState() and getCovariance()/setCovariance() exactly like the C++ code:
    % setState() marks the filter as initialised.

    properties (Access = private)
        initialised = false;
        state = zeros(0, 1);
        covariance = zeros(0, 0);
    end

    methods
        function reset(obj)
            obj.initialised = false;
        end

        function tf = isInitialised(obj)
            tf = obj.initialised;
        end

        % ---- Interface (overridden by the filter classes) ----
        function predictionStep(obj, gyro, dt) %#ok<INUSD>
        end

        function handleGPSMeasurement(obj, meas) %#ok<INUSD>
        end

        function handleLidarMeasurements(obj, dataset, map)
            % Assume No Correlation between the Measurements and Update Sequentially
            for k = 1:numel(dataset)
                obj.handleLidarMeasurement(dataset(k), map);
            end
        end

        function handleLidarMeasurement(obj, meas, map) %#ok<INUSD>
        end

        function vs = getVehicleState(obj)
            % Default: STATE VECTOR [X,Y,PSI,V,...]
            if obj.isInitialised()
                s = obj.getState();
                vs = car.vehicleState(s(1), s(2), s(3), s(4));
            else
                vs = car.vehicleState();
            end
        end

        function pos_cov = getVehicleStatePositionCovariance(obj)
            pos_cov = zeros(2, 2);
            cov = obj.getCovariance();
            if obj.isInitialised() && ~isempty(cov)
                pos_cov = cov(1:2, 1:2);
            end
        end
    end

    methods (Access = protected)
        function s = getState(obj)
            s = obj.state;
        end
        function c = getCovariance(obj)
            c = obj.covariance;
        end
        function setState(obj, s)
            obj.state = s;
            obj.initialised = true;
        end
        function setCovariance(obj, c)
            obj.covariance = c;
        end
    end
end
