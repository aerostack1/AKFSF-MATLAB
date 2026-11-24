function p = defaultParams()
% DEFAULTPARAMS  Default car simulation parameters (SimulationParams() in simulation.h).
p = struct();
p.profile_name = '';
p.time_step = 0.1;
p.end_time = 120;

p.gps_enabled = true;
p.gps_update_rate = 1.0;
p.gps_position_noise_std = 3;
p.gps_error_probability = 0.0;
p.gps_denied_x = 0.0;
p.gps_denied_y = 0.0;
p.gps_denied_range = -1.0;

p.lidar_enabled = false;
p.lidar_id_enabled = true;
p.lidar_update_rate = 10.0;
p.lidar_range_noise_std = 3;
p.lidar_theta_noise_std = 0.02;

p.gyro_enabled = true;
p.gyro_update_rate = 10.0;
p.gyro_noise_std = 0.001;
p.gyro_bias = 0.0;

p.car_initial_x = 0.0;
p.car_initial_y = 0.0;
p.car_initial_psi = 0.0;
p.car_initial_velocity = 5.0;

p.car_commands = {};
end
