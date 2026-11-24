function L = choleskyLower(P)
% CHOLESKYLOWER  Lower-triangular Cholesky factor (Eigen's cov.llt().matrixL()).
% Falls back to a symmetric matrix square root if P is not numerically positive definite,
% where MATLAB's chol would throw (Eigen silently returns a partial factor in that case).
[L, flag] = chol(P, 'lower');
if flag ~= 0
    P = 0.5 * (P + P');
    [V, D] = eig(P);
    L = V * diag(sqrt(max(diag(D), 0))) * V';
end
end
