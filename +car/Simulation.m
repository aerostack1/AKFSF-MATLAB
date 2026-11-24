classdef Simulation < handle
    % SIMULATION  2D car simulation loop: truth, sensors, filter and error logging (simulation.cpp).
    %
    %   sim = car.Simulation(filters.create('ekf_answer'));
    %   sim.reset(car.loadProfile(5));
    %   while sim.is_running, sim.update(); end
    %   sim.printStats();
    properties
        params                  % struct from car.loadProfile / car.defaultParams
        kalman_filter           % object derived from filters.KalmanFilterBase
        car_model               % car.Car
        beacons                 % car.BeaconMap
        gyro_sensor             % car.GyroSensor
        gps_sensor              % car.GPSSensor
        lidar_sensor            % car.LidarSensor

        is_paused = false;
        is_running = false;
        time_multiplier = 1;
        view_size = 100;

        time = 0.0;
        time_till_gyro = 0.0;
        time_till_gps = 0.0;
        time_till_lidar = 0.0;

        % Logs (one column per simulation step unless noted)
        n = 0;                          % number of logged truth samples
        t_hist = zeros(1, 0);           % time at end of each step (s)
        truth_hist = zeros(6, 0);       % [x; y; psi; V; yaw_rate; steering]
        nf = 0;                         % number of logged filter samples (once initialised)
        filter_t_hist = zeros(1, 0);
        filter_hist = zeros(4, 0);      % [x; y; psi; V]
        filter_cov_hist = zeros(3, 0);  % [Pxx; Pyy; Pxy]
        err_hist = zeros(4, 0);         % [ex; ey; epsi; eV]
        gps_hist = zeros(3, 0);         % [t; x; y]
        lidar_last = struct('range', {}, 'theta', {}, 'id', {});
    end

    methods
        function obj = Simulation(kalman_filter)
            if nargin < 1
                kalman_filter = filters.create('lkf_answer');
            end
            obj.kalman_filter = kalman_filter;
            obj.params = car.loadProfile(1);
            obj.car_model = car.Car();
            obj.beacons = car.BeaconMap();
            obj.gyro_sensor = car.GyroSensor();
            obj.gps_sensor = car.GPSSensor();
            obj.lidar_sensor = car.LidarSensor();
        end

        function reset(obj, params, quiet)
            if nargin > 1 && ~isempty(params)
                obj.params = params;
            end
            if nargin < 3
                quiet = false;
            end
            p = obj.params;
            obj.time = 0.0;
            obj.time_till_gyro = 0.0;
            obj.time_till_gps = 0.0;
            obj.time_till_lidar = 0.0;
            obj.is_running = true;
            obj.is_paused = false;

            obj.kalman_filter.reset();

            obj.gps_sensor.reset();
            obj.gps_sensor.setGPSNoiseStd(p.gps_position_noise_std);
            obj.gps_sensor.setGPSErrorProb(p.gps_error_probability);
            obj.gps_sensor.setGPSDeniedZone(p.gps_denied_x, p.gps_denied_y, p.gps_denied_range);

            obj.gyro_sensor.reset();
            obj.gyro_sensor.setGyroNoiseStd(p.gyro_noise_std);
            obj.gyro_sensor.setGyroBias(p.gyro_bias);

            obj.lidar_sensor.reset();
            obj.lidar_sensor.setLidarNoiseStd(p.lidar_range_noise_std, p.lidar_theta_noise_std);
            obj.lidar_sensor.setLidarDAEnabled(p.lidar_id_enabled);

            obj.car_model.reset(p.car_initial_x, p.car_initial_y, p.car_initial_psi, p.car_initial_velocity);
            for k = 1:numel(p.car_commands)
                obj.car_model.addVehicleCommand(p.car_commands{k});
            end

            nmax = ceil(p.end_time / p.time_step) + 2;
            obj.n = 0;
            obj.t_hist = zeros(1, nmax);
            obj.truth_hist = zeros(6, nmax);
            obj.nf = 0;
            obj.filter_t_hist = zeros(1, nmax);
            obj.filter_hist = zeros(4, nmax);
            obj.filter_cov_hist = zeros(3, nmax);
            obj.err_hist = zeros(4, nmax);
            obj.gps_hist = zeros(3, 0);
            obj.lidar_last = struct('range', {}, 'theta', {}, 'id', {});
            if ~quiet
                fprintf('Simulation: Reset (%s, filter %s)\n', p.profile_name, class(obj.kalman_filter));
            end
        end

        function update(obj, num_steps)
            % Advance the simulation by num_steps time steps (default: the time multiplier).
            if nargin < 2
                num_steps = obj.time_multiplier;
            end
            if ~obj.is_running || obj.is_paused
                return;
            end
            p = obj.params;
            dt = p.time_step;
            kf = obj.kalman_filter;
            for i = 1:num_steps
                if obj.time >= p.end_time
                    obj.is_running = false;
                    fprintf('Simulation: Reached End of Simulation Time (%g)\n', obj.time);
                    return;
                end

                % Update motion
                obj.car_model.update(obj.time, dt);
                vs = obj.car_model.model.current_state;
                obj.n = obj.n + 1;
                obj.t_hist(obj.n) = obj.time + dt;
                obj.truth_hist(:, obj.n) = [vs.x; vs.y; vs.psi; vs.V; vs.yaw_rate; vs.steering];

                % Gyro measurement / prediction step
                if p.gyro_enabled
                    if obj.time_till_gyro <= 0
                        meas = obj.gyro_sensor.generateGyroMeasurement(vs.yaw_rate);
                        kf.predictionStep(meas, dt);
                        obj.time_till_gyro = obj.time_till_gyro + 1.0 / p.gyro_update_rate;
                    end
                    obj.time_till_gyro = obj.time_till_gyro - dt;
                end

                % GPS measurement
                if p.gps_enabled
                    if obj.time_till_gps <= 0
                        gps_meas = obj.gps_sensor.generateGPSMeasurement(vs.x, vs.y);
                        kf.handleGPSMeasurement(gps_meas);
                        obj.gps_hist(:, end + 1) = [obj.time + dt; gps_meas.x; gps_meas.y];
                        obj.time_till_gps = obj.time_till_gps + 1.0 / p.gps_update_rate;
                    end
                    obj.time_till_gps = obj.time_till_gps - dt;
                end

                % Lidar measurement
                if p.lidar_enabled
                    if obj.time_till_lidar <= 0
                        lidar_meas = obj.lidar_sensor.generateLidarMeasurements(vs.x, vs.y, vs.psi, obj.beacons);
                        kf.handleLidarMeasurements(lidar_meas, obj.beacons);
                        obj.lidar_last = lidar_meas;
                        obj.time_till_lidar = obj.time_till_lidar + 1.0 / p.lidar_update_rate;
                    end
                    obj.time_till_lidar = obj.time_till_lidar - dt;
                end

                % Save filter history and errors
                if kf.isInitialised()
                    fs = kf.getVehicleState();
                    P = kf.getVehicleStatePositionCovariance();
                    obj.nf = obj.nf + 1;
                    k = obj.nf;
                    obj.filter_t_hist(k) = obj.time + dt;
                    obj.filter_hist(:, k) = [fs.x; fs.y; fs.psi; fs.V];
                    obj.filter_cov_hist(:, k) = [P(1, 1); P(2, 2); P(1, 2)];
                    obj.err_hist(:, k) = [fs.x - vs.x; fs.y - vs.y; util.wrapAngle(fs.psi - vs.psi); fs.V - vs.V];
                end

                obj.time = obj.time + dt;
            end
        end

        function stats = getStats(obj)
            % RMSE over the run, as shown on the C++ display (heading in degrees)
            e = obj.err_hist(:, 1:obj.nf);
            stats = struct();
            stats.profile = obj.params.profile_name;
            stats.filter = class(obj.kalman_filter);
            stats.x_rmse = util.calculateRMSE(e(1, :));
            stats.y_rmse = util.calculateRMSE(e(2, :));
            stats.heading_rmse_deg = 180.0 / pi * util.calculateRMSE(e(3, :));
            stats.velocity_rmse = util.calculateRMSE(e(4, :));
            stats.samples = obj.nf;
        end

        function printStats(obj)
            s = obj.getStats();
            fprintf('Stats: X RMSE %.3f m, Y RMSE %.3f m, Heading RMSE %.3f deg, Velocity RMSE %.3f m/s (%d samples)\n', ...
                s.x_rmse, s.y_rmse, s.heading_rmse_deg, s.velocity_rmse, s.samples);
        end

        function log = getLog(obj)
            % Trimmed copies of the logs, for plotting / saving
            log = struct();
            log.profile = obj.params.profile_name;
            log.filter = class(obj.kalman_filter);
            log.t = obj.t_hist(1:obj.n);
            log.truth = obj.truth_hist(:, 1:obj.n);
            log.filter_t = obj.filter_t_hist(1:obj.nf);
            log.estimate = obj.filter_hist(:, 1:obj.nf);
            log.pos_cov = obj.filter_cov_hist(:, 1:obj.nf);
            log.error = obj.err_hist(:, 1:obj.nf);
            log.gps = obj.gps_hist;
            log.beacons = [obj.beacons.x; obj.beacons.y];
            log.params = obj.params;
            log.stats = obj.getStats();
        end

        function increaseTimeMultiplier(obj)
            obj.time_multiplier = obj.time_multiplier + 1;
        end
        function decreaseTimeMultiplier(obj)
            if obj.time_multiplier > 1
                obj.time_multiplier = obj.time_multiplier - 1;
            end
        end
        function increaseZoom(obj)
            if obj.view_size > 25, obj.view_size = obj.view_size - 25; end
        end
        function decreaseZoom(obj)
            if obj.view_size < 400, obj.view_size = obj.view_size + 25; end
        end
        function togglePauseSimulation(obj)
            obj.is_paused = ~obj.is_paused;
        end
    end
end
