function q = quatConj(q)
% QUATCONJ  Quaternion conjugate ([w; x; y; z]).
q = [q(1); -q(2); -q(3); -q(4)];
end
