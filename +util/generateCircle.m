function pts = generateCircle(x, y, radius, num_points)
% GENERATECIRCLE  Circle points (2 x N), as in utils.cpp.
if nargin < 4
    num_points = 50;
end
theta = linspace(0, 2 * pi, num_points);
pts = [x + radius * cos(theta); y + radius * sin(theta)];
end
