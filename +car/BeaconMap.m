classdef BeaconMap < handle
    % BEACONMAP  200 lidar beacons placed uniformly in [-500,500]^2 m (BeaconMap in beacons.cpp).
    % Uses the same generator and draw order as the C++ code, so the beacons are in the same places.
    % Beacon ids are 0-based like the C++ code; an id of -1 means "no beacon".
    properties
        x = zeros(1, 0);
        y = zeros(1, 0);
        id = zeros(1, 0);
    end
    methods
        function obj = BeaconMap()
            gen = util.MT19937();   % std::mt19937 default seed
            for i = 1:200
                % C++: addBeacon(pos_dis(g), pos_dis(g)) - GCC evaluates the arguments right to left
                by = util.uniformReal(gen, -500.0, 500.0);
                bx = util.uniformReal(gen, -500.0, 500.0);
                obj.addBeacon(bx, by);
            end
        end

        function addBeacon(obj, bx, by)
            obj.id(end + 1) = numel(obj.x);
            obj.x(end + 1) = bx;
            obj.y(end + 1) = by;
        end

        function b = getBeaconWithId(obj, beacon_id)
            % Returns struct with fields x, y, id (id = -1 if not found)
            k = find(obj.id == beacon_id, 1);
            if isempty(k)
                b = struct('x', 0.0, 'y', 0.0, 'id', -1);
            else
                b = struct('x', obj.x(k), 'y', obj.y(k), 'id', obj.id(k));
            end
        end

        function b = getBeaconsWithinRange(obj, px, py, range)
            d = sqrt((obj.x - px) .^ 2 + (obj.y - py) .^ 2);
            k = find(d < range);
            b = struct('x', num2cell(obj.x(k)), 'y', num2cell(obj.y(k)), 'id', num2cell(obj.id(k)));
        end

        function b = getBeacons(obj)
            b = struct('x', num2cell(obj.x), 'y', num2cell(obj.y), 'id', num2cell(obj.id));
        end
    end
end
