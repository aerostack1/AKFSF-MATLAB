function c = constants()
% CONSTANTS  Physical constants for the rocket model (rocket_constants in rocket.h).
c = struct();
c.EARTH_RADIUS = 6371000.0;          % m (mean)
c.EARTH_MU = 3.986004418e14;         % m^3/s^2
c.EARTH_ROTATION_RATE = 7.292115e-5; % rad/s
c.G0 = 9.80665;                      % m/s^2
c.SEA_LEVEL_DENSITY = 1.225;         % kg/m^3
c.DENSITY_SCALE_HEIGHT = 8500.0;     % m
c.SEA_LEVEL_PRESSURE = 101325.0;     % Pa
c.PRESSURE_SCALE_HEIGHT = 7640.0;    % m
end
