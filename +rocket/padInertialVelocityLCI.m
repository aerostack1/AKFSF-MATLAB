function v = padInertialVelocityLCI(latitude, azimuth)
% PADINERTIALVELOCITYLCI  Inertial velocity of the pad at T+0 in LCI (m/s).
c = rocket.constants();
v = util.cross3(rocket.earthRotationVectorLCI(latitude, azimuth), [c.EARTH_RADIUS; 0; 0]);
end
