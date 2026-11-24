function p = loadProfile(profile)
% LOADPROFILE  Car motion/sensor profile 1-9 or 0 (loadSimulationNParameters() in main.cpp).
%   1 - Constant Velocity + GPS + GYRO + Zero Initial Conditions
%   2 - Constant Velocity + GPS + GYRO + Non-zero Initial Conditions
%   3 - Constant Speed Profile + GPS + GYRO
%   4 - Variable Speed Profile + GPS + GYRO
%   5-8 - Same as 1-4 + LIDAR
%   9 - CAPSTONE
%   0 - CAPSTONE BONUS (with No Lidar Data Association)
d2r = pi / 180.0;
switch profile
    case 1
        p = car.defaultParams();
        p.profile_name = '1 - Constant Velocity + GPS + GYRO + Zero Initial Conditions';
        p.car_initial_velocity = 5;
        p.car_initial_psi = d2r * 45.0;
        p.car_commands = {car.motionMoveTo(500, 500, 5)};
    case 2
        p = car.defaultParams();
        p.profile_name = '2 - Constant Velocity + GPS + GYRO + Non-zero Initial Conditions';
        p.car_initial_x = 500;
        p.car_initial_y = 500;
        p.car_initial_velocity = 5;
        p.car_initial_psi = d2r * -135.0;
        p.car_commands = {car.motionMoveTo(0, 0, 5)};
    case 3
        p = car.defaultParams();
        p.profile_name = '3 - Constant Speed Profile + GPS + GYRO';
        p.car_initial_velocity = 5;
        p.car_initial_psi = d2r * 45.0;
        p.car_commands = {car.motionMoveTo(100, 100, 5), car.motionMoveTo(100, -100, 5), ...
                          car.motionMoveTo(0, 100, 5), car.motionMoveTo(0, 0, 5)};
    case 4
        p = car.defaultParams();
        p.profile_name = '4 - Variable Speed Profile + GPS + GYRO';
        p.end_time = 200;
        p.car_initial_velocity = 0;
        p.car_initial_psi = d2r * 45.0;
        p.car_commands = {car.motionMoveTo(100, 100, 2), car.motionMoveTo(100, -100, 5), ...
                          car.motionMoveTo(0, 100, 7), car.motionMoveTo(0, 0, 2)};
    case 5
        p = car.loadProfile(1);
        p.profile_name = '5 - Constant Velocity + GPS + GYRO + LIDAR+ Zero Initial Conditions';
        p.lidar_enabled = true;
    case 6
        p = car.loadProfile(2);
        p.profile_name = '6 - Constant Velocity + GPS + GYRO + LIDAR + Non-zero Initial Conditions';
        p.lidar_enabled = true;
    case 7
        p = car.loadProfile(3);
        p.profile_name = '7 - Constant Speed Profile + GPS + GYRO + LIDAR';
        p.lidar_enabled = true;
    case 8
        p = car.loadProfile(4);
        p.profile_name = '8 - Variable Speed Profile + GPS + GYRO + LIDAR';
        p.lidar_enabled = true;
    case 9
        p = car.defaultParams();
        p.profile_name = '9 - CAPSTONE';
        p.gyro_enabled = true;
        p.lidar_enabled = true;
        p.end_time = 500;
        p.car_initial_x = 400;
        p.car_initial_y = -400;
        p.car_initial_velocity = 0;
        p.car_initial_psi = d2r * -90.0;
        p.gps_error_probability = 0.05;
        p.gps_denied_x = 250.0;
        p.gps_denied_y = -250.0;
        p.gps_denied_range = 100.0;
        p.gyro_bias = -3.1 / 180.0 * pi;
        p.car_commands = {car.motionStraight(3, -2), car.motionTurnTo(d2r * 90.0, -2), ...
            car.motionMoveTo(400, -300, 5), car.motionMoveTo(350, -300, 2), car.motionMoveTo(300, -250, 7), ...
            car.motionMoveTo(300, -300, 5), car.motionMoveTo(250, -250, 5), car.motionMoveTo(250, -300, 5), ...
            car.motionMoveTo(200, -250, 5), car.motionMoveTo(200, -300, 5), car.motionMoveTo(200, -150, 2), ...
            car.motionMoveTo(100, -100, -2), car.motionMoveTo(200, 0, 7), car.motionMoveTo(300, -100, 5), ...
            car.motionMoveTo(300, -300, 7), car.motionMoveTo(400, -300, 3), car.motionMoveTo(400, -400, 1)};
    case 0
        p = car.loadProfile(9);
        p.profile_name = '0 - CAPSTONE BONUS (with No Lidar Data Association)';
        p.lidar_id_enabled = false;
    otherwise
        error('car:loadProfile', 'Profile must be 0-9');
end
end
