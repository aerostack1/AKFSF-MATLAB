function w = quatRotate(q, v)
% QUATROTATE  Rotate vector v by unit quaternion q = [w; x; y; z] (Eigen: q * v).
u = q(2:4);
uv = [u(2) * v(3) - u(3) * v(2); u(3) * v(1) - u(1) * v(3); u(1) * v(2) - u(2) * v(1)];
uv = uv + uv;
w = v + q(1) * uv + [u(2) * uv(3) - u(3) * uv(2); u(3) * uv(1) - u(1) * uv(3); u(1) * uv(2) - u(2) * uv(1)];
end
