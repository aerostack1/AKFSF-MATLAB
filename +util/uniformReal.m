function x = uniformReal(gen, a, b)
% UNIFORMREAL  std::uniform_real_distribution<double>(a,b) draw (libstdc++), using util.MT19937.
x = a + (b - a) * gen.canonical();
end
