classdef NavFilter < handle
    % NAVFILTER  Rocket ascent navigation: loosely coupled INS/GNSS error-state EKF, 15 states
    % (RocketNavFilter in rocket_nav_filter.h / .cpp).
    %
    %  * The NOMINAL state (position, velocity, attitude quaternion, gyro bias, accelerometer bias) is
    %    propagated by integrating the IMU through the strapdown equations ("mechanisation").
    %  * The EKF estimates the small ERROR in that nominal state:
    %        dx = [ dr(3), dv(3), dtheta(3), dbg(3), dba(3) ]
    %    where dtheta is a small rotation in the navigation (LCI) frame: C_true = (I + [dtheta x]) C_est.
    %  * GNSS position fixes are the measurements, with a chi-square innovation gate. After each update the
    %    estimated error is injected back into the nominal state and reset to zero.
    %
    % Frame: LCI (see rocket.Rocket) - X up at the pad, Y downrange, Z crossrange; Earth centre at (-R,0,0).

    properties (Constant)
        NUM_STATES = 15;
        POS = 1:3;
        VEL = 4:6;
        ATT = 7:9;
        BG = 10:12;
        BA = 13:15;
        % Filter's own models (physical constants are shared knowledge; nothing here reads the truth model)
        EARTH_RADIUS = 6371000.0;
        EARTH_MU = 3.986004418e14;
    end

    % -------------------------------------------------- %
    % TUNING - YOU CAN MODIFY THESE CONSTANTS
    properties
        % Process noise power spectral densities
        ACCEL_NOISE_PSD = 2.0e-5;      % (m/s^2)^2/Hz  velocity random walk + mechanisation error
        GYRO_NOISE_PSD = 2.0e-7;       % rad^2/s       angle random walk + mechanisation error
        GYRO_BIAS_PSD = 1.0e-12;       % (rad/s)^2/s   bias instability
        ACCEL_BIAS_PSD = 1.0e-8;       % (m/s^2)^2/s
        % GNSS
        GNSS_MIN_STD = 3.0;            % m - floor on the receiver's self-reported accuracy
        GNSS_GATE_NIS = 21.1;          % chi-square, 3 dof, 99.99%
        GNSS_MAX_CONSECUTIVE_REJECTS = 5;   % then accept anyway: the filter is probably wrong
    end
    % -------------------------------------------------- %

    properties
        initialised = false;
        position = zeros(3, 1);
        velocity = zeros(3, 1);
        attitude = [1; 0; 0; 0];      % body -> LCI, [w; x; y; z]
        gyro_bias = zeros(3, 1);
        accel_bias = zeros(3, 1);
        covariance = eye(15);
        consecutive_rejects = 0;
        gnss_accepted = 0;
        gnss_rejected = 0;
        last_nis = NaN;
    end

    methods
        function obj = NavFilter()
            obj.reset();
        end

        function reset(obj)
            obj.initialised = false;
            obj.position = zeros(3, 1);
            obj.velocity = zeros(3, 1);
            obj.gyro_bias = zeros(3, 1);
            obj.accel_bias = zeros(3, 1);
            obj.attitude = [1; 0; 0; 0];
            obj.covariance = eye(15);
            obj.consecutive_rejects = 0;
            obj.gnss_accepted = 0;
            obj.gnss_rejected = 0;
        end

        function initialise(obj, init)
            % init: struct with position, velocity, attitude, position_std, velocity_std, tilt_std,
            %       azimuth_std, gyro_bias_std, accel_bias_std
            obj.position = init.position;
            obj.velocity = init.velocity;
            obj.attitude = util.quatNormalize(init.attitude);
            obj.gyro_bias = zeros(3, 1);
            obj.accel_bias = zeros(3, 1);
            sigma = [repmat(init.position_std, 3, 1);
                     repmat(init.velocity_std, 3, 1);
                     init.azimuth_std; init.tilt_std; init.tilt_std;    % dtheta about LCI X (vertical), Y, Z
                     repmat(init.gyro_bias_std, 3, 1);
                     repmat(init.accel_bias_std, 3, 1)];
            obj.covariance = diag(sigma .^ 2);
            obj.consecutive_rejects = 0;
            obj.gnss_accepted = 0;
            obj.gnss_rejected = 0;
            obj.initialised = true;
        end

        function tf = isInitialised(obj)
            tf = obj.initialised;
        end

        function predictionStep(obj, imu, dt)
            if ~obj.initialised
                return;
            end

            % ---- Nominal state: strapdown mechanisation ----
            omega = imu.body_rate - obj.gyro_bias;          % body rate (rad/s)
            f_body = imu.specific_force - obj.accel_bias;   % specific force (m/s^2)

            % IMU outputs are averages over the interval, so resolve the specific force at the mid-interval attitude
            q_mid = util.quatNormalize(util.quatMultiply(obj.attitude, rotationVectorToQuaternion(0.5 * omega * dt)));
            C_mid = util.quatToRotm(q_mid);
            f_nav = C_mid * f_body;

            [g, G] = obj.gravityModel(obj.position + 0.5 * obj.velocity * dt);
            accel = f_nav + g;

            obj.position = obj.position + obj.velocity * dt + 0.5 * accel * dt * dt;
            obj.velocity = obj.velocity + accel * dt;
            obj.attitude = util.quatNormalize(util.quatMultiply(obj.attitude, rotationVectorToQuaternion(omega * dt)));

            % ---- Error-state covariance ----
            A = zeros(15, 15);
            A(1:3, 4:6) = eye(3);          % POS <- VEL
            A(4:6, 1:3) = G;               % VEL <- POS
            A(4:6, 7:9) = -util.skew(f_nav);   % VEL <- ATT
            A(4:6, 13:15) = -C_mid;        % VEL <- BA
            A(7:9, 10:12) = -C_mid;        % ATT <- BG
            F = eye(15) + A * dt + 0.5 * (A * A) * dt * dt;

            Q = zeros(15, 15);
            Q(4:6, 4:6) = obj.ACCEL_NOISE_PSD * dt * eye(3);
            Q(7:9, 7:9) = obj.GYRO_NOISE_PSD * dt * eye(3);
            Q(10:12, 10:12) = obj.GYRO_BIAS_PSD * dt * eye(3);
            Q(13:15, 13:15) = obj.ACCEL_BIAS_PSD * dt * eye(3);

            P = F * obj.covariance * F' + Q;
            obj.covariance = 0.5 * (P + P');
        end

        function accepted = handleGnssMeasurement(obj, meas)
            accepted = false;
            if ~obj.initialised
                return;
            end

            H = [eye(3), zeros(3, 12)];
            gnss_std = max(meas.reported_std, obj.GNSS_MIN_STD);
            R = gnss_std * gnss_std * eye(3);

            innovation = meas.position - obj.position;
            P = obj.covariance;
            S = P(1:3, 1:3) + R;              % H * P * H' + R
            S_inv = inv(S);
            nis = innovation' * S_inv * innovation;
            obj.last_nis = nis;

            % Innovation gate: reject outliers unless too many in a row have been rejected
            if nis > obj.GNSS_GATE_NIS && obj.consecutive_rejects < obj.GNSS_MAX_CONSECUTIVE_REJECTS
                obj.consecutive_rejects = obj.consecutive_rejects + 1;
                obj.gnss_rejected = obj.gnss_rejected + 1;
                return;
            end
            obj.consecutive_rejects = 0;
            obj.gnss_accepted = obj.gnss_accepted + 1;
            accepted = true;

            K = P(:, 1:3) * S_inv;            % P * H' * S^-1
            dx = K * innovation;

            % Joseph form
            I_KH = eye(15) - K * H;
            P = I_KH * P * I_KH' + K * R * K';
            obj.covariance = 0.5 * (P + P');

            % Inject the error estimate into the nominal state (error reset; reset Jacobian ~ I)
            obj.position = obj.position + dx(1:3);
            obj.velocity = obj.velocity + dx(4:6);
            obj.attitude = util.quatNormalize(util.quatMultiply(rotationVectorToQuaternion(dx(7:9)), obj.attitude));
            obj.gyro_bias = obj.gyro_bias + dx(10:12);
            obj.accel_bias = obj.accel_bias + dx(13:15);
        end

        function r = getPosition(obj), r = obj.position; end
        function v = getVelocity(obj), v = obj.velocity; end
        function q = getAttitude(obj), q = obj.attitude; end
        function b = getGyroBias(obj), b = obj.gyro_bias; end
        function b = getAccelBias(obj), b = obj.accel_bias; end
        function P = getPositionCovariance(obj), P = obj.covariance(1:3, 1:3); end
        function P = getVelocityCovariance(obj), P = obj.covariance(4:6, 4:6); end
        function P = getAttitudeCovariance(obj), P = obj.covariance(7:9, 7:9); end
        function n = getGnssAccepted(obj), n = obj.gnss_accepted; end
        function n = getGnssRejected(obj), n = obj.gnss_rejected; end
    end

    methods (Access = private)
        function [g, G] = gravityModel(obj, position)
            r = position + [obj.EARTH_RADIUS; 0; 0];
            rn = norm(r);
            k = obj.EARTH_MU / (rn * rn * rn);
            g = -k * r;
            G = k * (3.0 * (r * r') / (rn * rn) - eye(3));   % d(g)/d(position)
        end
    end
end

function q = rotationVectorToQuaternion(rotation)
angle = norm(rotation);
if angle < 1e-12
    q = util.quatNormalize([1.0; 0.5 * rotation(:)]);
else
    q = util.quatFromAxisAngle(angle, rotation / angle);
end
end
