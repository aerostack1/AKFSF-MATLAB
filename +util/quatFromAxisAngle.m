function q = quatFromAxisAngle(angle, axis)
% QUATFROMAXISANGLE  Quaternion [w; x; y; z] of a rotation by angle (rad) about a unit axis
% (Eigen: Quaterniond(AngleAxisd(angle, axis))).
h = 0.5 * angle;
q = [cos(h); sin(h) * axis(:)];
end
