function [value, dist] = normalSample(gen, dist, mean_value, std_value)
% NORMALSAMPLE  One draw from a normal distribution, mirroring libstdc++ std::normal_distribution.
%
%   dist = struct('saved', 0, 'available', false);   % a fresh std::normal_distribution object
%   [v, dist] = util.normalSample(gen, dist, 0, sigma);
%
% libstdc++ uses the Marsaglia polar method, which produces two values per accepted pair and caches
% the second one inside the distribution object. Passing the same 'dist' struct between calls keeps
% that cache (like re-using one C++ distribution object); creating a new struct discards it (like
% constructing a new distribution object, which the original sensors do on every call).
if dist.available
    dist.available = false;
    z = dist.saved;
else
    r2 = 0;
    while r2 > 1.0 || r2 == 0.0
        x = 2.0 * gen.canonical() - 1.0;
        y = 2.0 * gen.canonical() - 1.0;
        r2 = x * x + y * y;
    end
    mult = sqrt(-2.0 * log(r2) / r2);
    dist.saved = x * mult;
    dist.available = true;
    z = y * mult;
end
value = z * std_value + mean_value;
end
