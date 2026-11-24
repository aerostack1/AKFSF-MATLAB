function s = vehicleState(x, y, psi, V, yaw_rate, steering)
% VEHICLESTATE  2D vehicle state struct (VehicleState in car.h).
%   s = car.vehicleState()                      -> all zeros
%   s = car.vehicleState(x, y, psi, V)
%   s = car.vehicleState(x, y, psi, V, yaw_rate, steering)
if nargin < 1, x = 0.0; end
if nargin < 2, y = 0.0; end
if nargin < 3, psi = 0.0; end
if nargin < 4, V = 0.0; end
if nargin < 5, yaw_rate = 0.0; end
if nargin < 6, steering = 0.0; end
s = struct('x', x, 'y', y, 'psi', psi, 'V', V, 'yaw_rate', yaw_rate, 'steering', steering);
end
