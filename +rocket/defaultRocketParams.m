function p = defaultRocketParams()
% DEFAULTROCKETPARAMS  Generic two-stage kerosene/LOX booster from 28.5 deg N, due east (RocketParams in rocket.h).
% Representative of the class, not of a specific vehicle.
p = struct();
p.stage1 = struct('dry_mass', 25000.0, 'propellant_mass', 395000.0, 'thrust_vac', 8.2e6, 'isp_vac', 311.0, 'isp_sl', 282.0);
p.stage2 = struct('dry_mass', 4000.0, 'propellant_mass', 92000.0, 'thrust_vac', 0.98e6, 'isp_vac', 348.0, 'isp_sl', 200.0);
p.payload_mass = 10000.0;          % kg (includes fairing, never jettisoned)
p.reference_area = 10.75;          % m^2
p.launch_latitude = 28.5 * pi / 180.0;   % rad
p.launch_azimuth = 90.0 * pi / 180.0;    % rad, clockwise from north: INERTIAL azimuth of the target orbit plane
p.pitch_kick_speed = 60.0;         % m/s (air-relative) - end of vertical rise
p.pitch_kick_angle = 8.0 * pi / 180.0;   % rad
p.staging_coast_time = 3.0;        % s
p.target_altitude = 200000.0;      % m
p.guidance_min_time_to_go = 10.0;  % s
p.max_turn_rate = 2.0 * pi / 180.0;      % rad/s
p.attitude_gain = 1.0;             % 1/s
end
