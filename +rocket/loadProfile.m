function p = loadProfile(profile)
% LOADPROFILE  3D booster-ascent-to-LEO scenarios R1-R4 (rocket_profiles.cpp; keys F1-F4 in the C++ simulator).
%   1 - R1: 3D Ascent + GNSS + IMU (due east, 28.5 deg inclination)
%   2 - R2: CoCom-limited GNSS + IMU (GNSS silent above 18 km and 515 m/s, ~T+75 s)
%   3 - R3: Degraded GNSS (10 m, 5% multipath outliers) + biased MEMS-grade IMU
%   4 - R4: CAPSTONE - 45 deg azimuth (51.6 deg inclination) + CoCom GNSS + biased IMU
DEG = pi / 180.0;
p = rocket.defaultSimParams();
switch profile
    case 1
        p.profile_name = 'R1 - 3D Ascent + GNSS + IMU';
    case 2
        p.profile_name = 'R2 - 3D Ascent + CoCom-Limited GNSS + IMU';
        p.gnss_cocom_limit = true;     % receiver goes silent above 18 km and 515 m/s: coast on the IMU
    case 3
        p.profile_name = 'R3 - 3D Ascent + Degraded GNSS + Biased IMU';
        p.gnss_noise_std = 10.0;
        p.gnss_bad_fix_probability = 0.05;                 % multipath / bad-geometry outliers
        p.gnss_bad_fix_std = 300.0;
        p.gyro_bias = [0.010; -0.008; 0.012] * DEG;        % deg/s, uncalibrated MEMS class
        p.accel_bias = [0.05; -0.03; 0.04];                % m/s^2 (~3-5 mg)
    case 4
        p.profile_name = 'R4 - CAPSTONE: 45 deg Azimuth + CoCom GNSS + Biased IMU';
        p.rocket.launch_azimuth = 45.0 * DEG;   % ~52 deg inclination; the pad velocity is now partly out of plane
        p.gnss_cocom_limit = true;
        p.gyro_bias = [0.003; -0.002; 0.004] * DEG;        % ~10 deg/hr, good MEMS / tactical class
        p.accel_bias = [0.02; -0.015; 0.01];               % m/s^2 (~1-2 mg)
    otherwise
        error('rocket:loadProfile', 'Rocket profile must be 1-4');
end
end
