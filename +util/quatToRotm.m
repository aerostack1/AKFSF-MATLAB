function C = quatToRotm(q)
% QUATTOROTM  Rotation matrix of a unit quaternion [w; x; y; z] (Eigen: q.toRotationMatrix()).
w = q(1); x = q(2); y = q(3); z = q(4);
tx = 2 * x; ty = 2 * y; tz = 2 * z;
twx = tx * w; twy = ty * w; twz = tz * w;
txx = tx * x; txy = ty * x; txz = tz * x;
tyy = ty * y; tyz = tz * y; tzz = tz * z;
C = [1 - (tyy + tzz), txy - twz, txz + twy;
     txy + twz, 1 - (txx + tzz), tyz - twx;
     txz - twy, tyz + twx, 1 - (txx + tyy)];
end
