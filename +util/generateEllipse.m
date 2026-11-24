function pts = generateEllipse(x, y, sigma_xx, sigma_yy, sigma_xy, num_points)
% GENERATEELLIPSE  3-sigma covariance ellipse points (2 x N), as in utils.cpp.
if nargin < 6
    num_points = 50;
end
P = [sigma_xx, sigma_xy; sigma_xy, sigma_yy];
[U, S, ~] = svd(P);
D = U * diag(3.0 * sqrt(max(diag(S), 0)));
theta = linspace(0, 2 * pi, num_points);
pts = D * [cos(theta); sin(theta)];
pts(1, :) = pts(1, :) + x;
pts(2, :) = pts(2, :) + y;
end
