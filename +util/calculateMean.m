function m = calculateMean(data)
% CALCULATEMEAN  Mean of a vector (NaN for an empty vector), as in utils.cpp.
if isempty(data)
    m = NaN;
    return;
end
m = sum(data(:)) / numel(data);
end
