classdef MT19937 < handle
    % MT19937  Mersenne Twister (32-bit) that reproduces C++ std::mt19937 bit-for-bit.
    %
    %   g = util.MT19937();       % default seed 5489, same as std::mt19937()
    %   g = util.MT19937(1001);   % same as std::mt19937(1001u)
    %   u = g.next();             % next raw 32-bit output (as a double)
    %   x = g.canonical();        % libstdc++ std::generate_canonical<double,53>: (u1 + u2*2^32)/2^64
    %
    % The simulation uses this generator (plus util.uniformReal / util.normalSample, which mirror
    % libstdc++'s uniform_real_distribution / normal_distribution) so the MATLAB port draws exactly the
    % same random numbers as the original C++ program built with GCC/libstdc++. Plain MATLAB rand/randn
    % would work just as well statistically; this only exists so results can be compared one-to-one.

    properties (Access = private)
        mt      % 1x624 state (doubles holding uint32 values)
        idx     % next index into buf (1..625)
        buf     % 1x624 tempered outputs of the current block
    end

    methods
        function obj = MT19937(seed)
            if nargin < 1
                seed = 5489;
            end
            obj.seed(seed);
        end

        function seed(obj, s)
            mt = zeros(1, 624);
            mt(1) = mod(s, 4294967296);
            for i = 2:624
                prev = mt(i-1);
                x = bitxor(prev, bitshift(prev, -30));
                % 1812433253 * x + (i-1)  mod 2^32, split to stay exact in double precision
                xlo = mod(x, 65536);
                xhi = (x - xlo) / 65536;
                a = 1812433253;
                v = mod(a * xlo + mod(a * xhi, 65536) * 65536 + (i - 1), 4294967296);
                mt(i) = v;
            end
            obj.mt = mt;
            obj.idx = 625;
            obj.buf = zeros(1, 624);
        end

        function u = next(obj)
            if obj.idx > 624
                obj.twist();
            end
            u = obj.buf(obj.idx);
            obj.idx = obj.idx + 1;
        end

        function x = canonical(obj)
            % std::generate_canonical<double, 53>(mt19937) as implemented by libstdc++
            if obj.idx > 623
                lo = obj.next();
                hi = obj.next();
            else
                lo = obj.buf(obj.idx);
                hi = obj.buf(obj.idx + 1);
                obj.idx = obj.idx + 2;
            end
            x = (lo + hi * 4294967296) / 18446744073709551616;
            if x >= 1
                x = 1 - eps(1) / 2;
            end
        end
    end

    methods (Access = private)
        function twist(obj)
            mt = obj.mt;
            UPPER = 2147483648;   % 0x80000000
            LOWER = 2147483647;   % 0x7fffffff
            MATRIX_A = 2567483615; % 0x9908b0df
            % The recurrence can be evaluated in four vectorised chunks (each chunk only reads values that
            % are either still old or already updated, exactly like the sequential loop).
            ranges = {1:227, 228:454, 455:623};
            for c = 1:numel(ranges)
                k = ranges{c};
                y = bitor(bitand(mt(k), UPPER), bitand(mt(k + 1), LOWER));
                kk = mod(k + 396, 624) + 1;   % index of element k+397 (1-based, wrapped)
                mt(k) = bitxor(bitxor(mt(kk), bitshift(y, -1)), MATRIX_A * bitand(y, 1));
            end
            y = bitor(bitand(mt(624), UPPER), bitand(mt(1), LOWER));
            mt(624) = bitxor(bitxor(mt(397), bitshift(y, -1)), MATRIX_A * bitand(y, 1));
            obj.mt = mt;
            % Tempering
            y = mt;
            y = bitxor(y, bitshift(y, -11));
            y = bitxor(y, bitand(mod(y * 128, 4294967296), 2636928640));     % (y << 7) & 0x9d2c5680
            y = bitxor(y, bitand(mod(y * 32768, 4294967296), 4022730752));   % (y << 15) & 0xefc60000
            y = bitxor(y, bitshift(y, -18));
            obj.buf = y;
            obj.idx = 1;
        end
    end
end
