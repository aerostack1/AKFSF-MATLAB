function tf = hasSignBit(x)
% HASSIGNBIT  True for negative numbers including -0 (std::signbit).
tf = x < 0 || (x == 0 && 1 / x < 0);
end
