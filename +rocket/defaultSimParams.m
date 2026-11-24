function p = defaultSimParams()
% DEFAULTSIMPARAMS  Default rocket simulation parameters (RocketSimulationParams() in rocket_simulation.cpp).
% Sensor values are representative of their class (space-qualified GNSS receiver, tactical / MEMS-grade
% IMU), not of a specific part:
%   GNSS 1 Hz, 5 m per axis.  Gyro 0.001 rad/s per sample at 10 Hz (~1.1 deg/sqrt(hr) angle random walk).
%   Accel 0.01 m/s^2 per sample at 10 Hz (~0.19 m/s/sqrt(hr) velocity random walk).
%   Alignment: 1 m, 0.05 m/s, 0.05 deg tilt, 0.3 deg azimuth.
DEG = pi / 180.0;
p = struct();
p.profile_name = '';
p.time_step = 0.1;              % s (also the IMU interval)
p.end_time = 650.0;             % s
p.rocket = rocket.defaultRocketParams();

% GNSS
p.gnss_enabled = true;
p.gnss_update_rate = 1.0;       % Hz
p.gnss_noise_std = 5.0;         % m, per axis
p.gnss_bad_fix_probability = 0.0;
p.gnss_bad_fix_std = 300.0;     % m, extra error on a bad fix
p.gnss_cocom_limit = false;

% IMU
p.gyro_noise_std = 0.001;       % rad/s per sample
p.gyro_bias = zeros(3, 1);      % rad/s
p.accel_noise_std = 0.01;       % m/s^2 per sample
p.accel_bias = zeros(3, 1);     % m/s^2

% Pre-launch alignment errors: the filter's initial attitude is the truth rotated by a random error
% drawn with these standard deviations (and the filter is told these values as its initial sigmas).
p.align_position_std = 1.0;     % m
p.align_velocity_std = 0.05;    % m/s
p.align_tilt_std = 0.05 * DEG;  % rad
p.align_azimuth_std = 0.3 * DEG;% rad
p.init_gyro_bias_std = 0.02 * DEG;  % rad/s   (filter's prior)
p.init_accel_bias_std = 0.1;        % m/s^2   (filter's prior)
end
