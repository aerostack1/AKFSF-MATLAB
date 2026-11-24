function m = skew(v)
% SKEW  Cross-product matrix: skew(a) * b = cross(a, b).
m = [0, -v(3), v(2);
     v(3), 0, -v(1);
     -v(2), v(1), 0];
end
