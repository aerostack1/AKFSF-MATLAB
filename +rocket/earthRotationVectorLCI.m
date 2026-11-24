function w = earthRotationVectorLCI(latitude, azimuth)
% EARTHROTATIONVECTORLCI  Earth spin vector in the Launch-Centred Inertial frame (rad/s).
c = rocket.constants();
w = c.EARTH_ROTATION_RATE * [sin(latitude); cos(latitude) * cos(azimuth); cos(latitude) * sin(azimuth)];
end
