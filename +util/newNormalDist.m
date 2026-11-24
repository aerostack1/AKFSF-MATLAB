function dist = newNormalDist()
% NEWNORMALDIST  State of a freshly constructed std::normal_distribution (no cached value).
dist = struct('saved', 0, 'available', false);
end
