function q = quatMultiply(a, b)
% QUATMULTIPLY  Hamilton product a*b of quaternions stored as [w; x; y; z] (Eigen::Quaterniond order).
q = [a(1) * b(1) - a(2) * b(2) - a(3) * b(3) - a(4) * b(4);
     a(1) * b(2) + a(2) * b(1) + a(3) * b(4) - a(4) * b(3);
     a(1) * b(3) + a(3) * b(1) + a(4) * b(2) - a(2) * b(4);
     a(1) * b(4) + a(4) * b(1) + a(2) * b(3) - a(3) * b(2)];
end
