function C = axisAngleRotm(angle, axis)
% AXISANGLEROTM  Rotation matrix for a rotation by angle (rad) about a unit axis (Rodrigues).
a = axis(:);
K = [0, -a(3), a(2); a(3), 0, -a(1); -a(2), a(1), 0];
C = cos(angle) * eye(3) + sin(angle) * K + (1 - cos(angle)) * (a * a');
end
