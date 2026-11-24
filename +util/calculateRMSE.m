function rmse = calculateRMSE(data)
% CALCULATERMSE  Root mean square of a vector (0 for an empty vector), as in utils.cpp.
if isempty(data)
    rmse = 0.0;
    return;
end
rmse = sqrt(sum(data(:) .^ 2) / numel(data));
end
