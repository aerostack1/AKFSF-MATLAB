function c = cross3(a, b)
% CROSS3  Cross product of two 3x1 vectors (faster than cross() for the inner loops).
c = [a(2) * b(3) - a(3) * b(2); a(3) * b(1) - a(1) * b(3); a(1) * b(2) - a(2) * b(1)];
end
