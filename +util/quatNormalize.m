function q = quatNormalize(q)
% QUATNORMALIZE  Unit quaternion.
q = q / norm(q);
end
