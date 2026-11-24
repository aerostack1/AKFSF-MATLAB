function angle = wrapAngle(angle)
% WRAPANGLE  Wrap an angle (rad) into (-pi, pi]. Same as wrapAngle() in utils.cpp (uses C fmod = rem).
angle = rem(angle, 2.0 * pi);
if angle <= -pi
    angle = angle + 2.0 * pi;
elseif angle > pi
    angle = angle - 2.0 * pi;
end
end
