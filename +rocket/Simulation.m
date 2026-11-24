classdef Simulation < handle
    % SIMULATION  3D rocket ascent simulation: truth, IMU/GNSS sensors, 15-state nav filter, logging and
    % statistics (RocketSimulation in rocket_simulation.h / .cpp).
    %
    %   sim = rocket.Simulation();
    %   sim.reset(rocket.loadProfile(1));
    %   while sim.is_running, sim.update(); end
    %   sim.printStats();
    properties (Constant)
        ALIGNMENT_SEED = 3003;
    end
    properties
        params
        rocket_model        % rocket.Rocket
        nav_filter          % rocket.NavFilter
        gnss                % rocket.GnssSensor3D
        imu                 % rocket.ImuSensor

        is_paused = false;
        is_running = false;
        time_multiplier = 1;
        view_size = 20000.0;
        earth_fixed_view = true;
        time = 0.0;
        time_till_gnss = 0.0;
        gnss_locked_out = false;

        % Logs: one column per step
        n = 0;
        t_hist = zeros(1, 0);
        truth_hist = zeros(3, 0);       % truth position (LCI, m)
        truth_vel_hist = zeros(3, 0);
        filter_hist = zeros(3, 0);      % estimated position (LCI, m)
        filter_vel_hist = zeros(3, 0);
        pos_cov_hist = zeros(6, 0);     % [Pxx Pyy Pzz Pxy Pxz Pyz]
        err_hist = zeros(5, 0);         % [ex; ey; ez; |ev|; att_err(rad)]
        nees_hist = zeros(1, 0);        % position NEES (3 dof)
        alt_hist = zeros(1, 0);
        phase_hist = zeros(1, 0);
        gnss_hist = zeros(4, 0);        % [t; x; y; z] of every fix the receiver output
        gnss_used = zeros(1, 0);        % 1 = accepted by the gate, 0 = rejected
    end

    methods
        function obj = Simulation()
            obj.params = rocket.loadProfile(1);
            obj.rocket_model = rocket.Rocket(obj.params.rocket);
            obj.nav_filter = rocket.NavFilter();
            obj.gnss = rocket.GnssSensor3D();
            obj.imu = rocket.ImuSensor();
        end

        function reset(obj, params, verbose)
            if nargin > 1 && ~isempty(params)
                obj.params = params;
                obj.view_size = 20000.0;
            end
            if nargin < 3
                verbose = true;
            end
            p = obj.params;
            obj.time = 0.0;
            obj.time_till_gnss = 0.0;
            obj.gnss_locked_out = false;
            obj.is_running = true;
            obj.is_paused = false;

            obj.rocket_model.verbose = verbose;
            obj.rocket_model.reset(p.rocket);

            obj.gnss.reset();
            obj.gnss.setNoiseStd(p.gnss_noise_std);
            obj.gnss.setBadFixProbability(p.gnss_bad_fix_probability);
            obj.gnss.setBadFixStd(p.gnss_bad_fix_std);
            obj.gnss.setCocomLimit(p.gnss_cocom_limit);

            obj.imu.reset();
            obj.imu.setGyroNoiseStd(p.gyro_noise_std);
            obj.imu.setGyroBias(p.gyro_bias);
            obj.imu.setAccelNoiseStd(p.accel_noise_std);
            obj.imu.setAccelBias(p.accel_bias);

            % Pre-launch alignment: the filter starts from the pad survey and an imperfect attitude alignment.
            % One std::normal_distribution object is used for all nine draws; each Eigen::Vector3d(...) is
            % filled right to left (GCC argument evaluation order), reproduced here.
            gen = util.MT19937(rocket.Simulation.ALIGNMENT_SEED);
            d = util.newNormalDist();
            [u, d] = draw3(gen, d);
            init = struct();
            init.position = obj.rocket_model.getPosition() + p.align_position_std * u;
            [u, d] = draw3(gen, d);
            init.velocity = obj.rocket_model.getVelocity() + p.align_velocity_std * u;
            [u, ~] = draw3(gen, d);
            attitude_error = [p.align_azimuth_std * u(1); p.align_tilt_std * u(2); p.align_tilt_std * u(3)];
            init.attitude = util.quatMultiply(smallRotation(attitude_error), obj.rocket_model.getAttitude());
            init.position_std = p.align_position_std;
            init.velocity_std = p.align_velocity_std;
            init.tilt_std = p.align_tilt_std;
            init.azimuth_std = p.align_azimuth_std;
            init.gyro_bias_std = p.init_gyro_bias_std;
            init.accel_bias_std = p.init_accel_bias_std;
            obj.nav_filter.reset();
            obj.nav_filter.initialise(init);

            nmax = ceil(p.end_time / p.time_step) + 2;
            obj.n = 0;
            obj.t_hist = zeros(1, nmax);
            obj.truth_hist = zeros(3, nmax);
            obj.truth_vel_hist = zeros(3, nmax);
            obj.filter_hist = zeros(3, nmax);
            obj.filter_vel_hist = zeros(3, nmax);
            obj.pos_cov_hist = zeros(6, nmax);
            obj.err_hist = zeros(5, nmax);
            obj.nees_hist = zeros(1, nmax);
            obj.alt_hist = zeros(1, nmax);
            obj.phase_hist = zeros(1, nmax);
            obj.gnss_hist = zeros(4, 0);
            obj.gnss_used = zeros(1, 0);

            if verbose
                fprintf('Rocket Simulation: Reset (%s)\n', p.profile_name);
            end
        end

        function update(obj, num_steps)
            if nargin < 2
                num_steps = obj.time_multiplier;
            end
            if ~obj.is_running || obj.is_paused
                return;
            end
            p = obj.params;
            dt = p.time_step;
            rk = obj.rocket_model;
            nf = obj.nav_filter;
            for i = 1:num_steps
                if obj.time >= p.end_time
                    obj.is_running = false;
                    fprintf('Rocket Simulation: Reached End of Simulation Time (%g)\n', obj.time);
                    return;
                end

                rk.update(obj.time, dt);
                if rk.hasImpacted()
                    obj.is_running = false;
                    fprintf('Rocket Simulation: Vehicle Impacted Ground (%g)\n', obj.time);
                    return;
                end

                % IMU drives the filter prediction every step
                imu_meas = obj.imu.generateMeasurement(rk.s.body_rate_avg, rk.s.specific_force_avg);
                nf.predictionStep(imu_meas, dt);

                % GNSS
                if p.gnss_enabled
                    if obj.time_till_gnss <= 0.0
                        [valid, meas] = obj.gnss.generateMeasurement(rk.s.r, rk.getAltitude(), rk.getAirspeed());
                        obj.gnss_locked_out = ~valid;
                        if valid
                            accepted = nf.handleGnssMeasurement(meas);
                            obj.gnss_hist(:, end + 1) = [obj.time + dt; meas.position];
                            obj.gnss_used(end + 1) = accepted;
                        end
                        obj.time_till_gnss = obj.time_till_gnss + 1.0 / p.gnss_update_rate;
                    end
                    obj.time_till_gnss = obj.time_till_gnss - dt;
                end

                % Histories and errors
                truth = rk.s.r;
                est = nf.position;
                Pp = nf.covariance(1:3, 1:3);
                e = est - truth;
                k = obj.n + 1;
                obj.n = k;
                obj.t_hist(k) = obj.time + dt;
                obj.truth_hist(:, k) = truth;
                obj.truth_vel_hist(:, k) = rk.s.v;
                obj.filter_hist(:, k) = est;
                obj.filter_vel_hist(:, k) = nf.velocity;
                obj.pos_cov_hist(:, k) = [Pp(1, 1); Pp(2, 2); Pp(3, 3); Pp(1, 2); Pp(1, 3); Pp(2, 3)];
                obj.err_hist(:, k) = [e; norm(nf.velocity - rk.s.v); attitudeError(nf.attitude, rk.s.q)];
                obj.nees_hist(k) = e' * (Pp \ e);
                obj.alt_hist(k) = rk.getAltitude();
                obj.phase_hist(k) = rk.s.phase;

                obj.time = obj.time + dt;
            end
        end

        function stats = getStats(obj)
            e = obj.err_hist(:, 1:obj.n);
            stats = struct();
            stats.profile = obj.params.profile_name;
            stats.pos_rmse = [util.calculateRMSE(e(1, :)), util.calculateRMSE(e(2, :)), util.calculateRMSE(e(3, :))];
            stats.vel_rmse = util.calculateRMSE(e(4, :));
            stats.att_rmse_deg = util.calculateRMSE(e(5, :)) * 180.0 / pi;
            stats.gnss_accepted = obj.nav_filter.gnss_accepted;
            stats.gnss_rejected = obj.nav_filter.gnss_rejected;
            stats.samples = obj.n;
            stats.mean_pos_nees = util.calculateMean(obj.nees_hist(1:obj.n));
            stats.orbit = obj.rocket_model.getOrbit();
            stats.phase = obj.rocket_model.getPhaseName();
            stats.max_q = obj.rocket_model.getMaxDynamicPressure();
        end

        function printStats(obj)
            s = obj.getStats();
            fprintf('Stats: Pos RMSE X %.2f Y %.2f Z %.2f m, Vel RMSE %.3f m/s, Att RMSE %.4f deg, GNSS used %d rejected %d (%d samples)\n', ...
                s.pos_rmse(1), s.pos_rmse(2), s.pos_rmse(3), s.vel_rmse, s.att_rmse_deg, s.gnss_accepted, s.gnss_rejected, s.samples);
            fprintf('       Mean position NEES %.2f (3 dof: ~3 means the covariance matches the actual errors)\n', s.mean_pos_nees);
        end

        function log = getLog(obj)
            k = 1:obj.n;
            log = struct();
            log.profile = obj.params.profile_name;
            log.params = obj.params;
            log.t = obj.t_hist(k);
            log.truth = obj.truth_hist(:, k);
            log.truth_vel = obj.truth_vel_hist(:, k);
            log.estimate = obj.filter_hist(:, k);
            log.estimate_vel = obj.filter_vel_hist(:, k);
            log.pos_cov = obj.pos_cov_hist(:, k);
            log.error = obj.err_hist(:, k);
            log.nees = obj.nees_hist(k);
            log.altitude = obj.alt_hist(k);
            log.phase = obj.phase_hist(k);
            log.gnss = obj.gnss_hist;
            log.gnss_used = obj.gnss_used;
            log.events = obj.rocket_model.event_log;
            log.stats = obj.getStats();
        end

        % ---- Display frame helpers ----
        function C = earthFixedRotation(obj, time)
            % LCI -> Earth-fixed. The Earth-fixed frame coincides with LCI at T+0 and then turns with the Earth.
            w = rocket.earthRotationVectorLCI(obj.params.rocket.launch_latitude, obj.params.rocket.launch_azimuth);
            C = util.axisAngleRotm(-norm(w) * time, w / norm(w));
        end

        function increaseTimeMultiplier(obj), obj.time_multiplier = obj.time_multiplier + 1; end
        function decreaseTimeMultiplier(obj)
            if obj.time_multiplier > 1, obj.time_multiplier = obj.time_multiplier - 1; end
        end
        function increaseZoom(obj), obj.view_size = max(200.0, obj.view_size / 1.5); end
        function decreaseZoom(obj), obj.view_size = min(8.0e6, obj.view_size * 1.5); end
        function togglePauseSimulation(obj), obj.is_paused = ~obj.is_paused; end
        function toggleViewFrame(obj), obj.earth_fixed_view = ~obj.earth_fixed_view; end
    end
end

function [v, d] = draw3(gen, d)
% Eigen::Vector3d(unit(g), unit(g), unit(g)) with GCC's right-to-left argument evaluation
[vz, d] = util.normalSample(gen, d, 0.0, 1.0);
[vy, d] = util.normalSample(gen, d, 0.0, 1.0);
[vx, d] = util.normalSample(gen, d, 0.0, 1.0);
v = [vx; vy; vz];
end

function a = attitudeError(estimate, truth)
q = util.quatMultiply(estimate, util.quatConj(truth));
a = 2.0 * acos(min(1.0, abs(q(1))));
end

function q = smallRotation(rotation)
angle = norm(rotation);
if angle < 1e-15
    q = [1; 0; 0; 0];
else
    q = util.quatFromAxisAngle(angle, rotation / angle);
end
end
