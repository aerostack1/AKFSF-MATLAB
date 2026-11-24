classdef LidarSensor < handle
    % LIDARSENSOR  Range/bearing to every beacon within 90 m, optional data-association ids (sensors.cpp).
    properties
        gen
        range_noise_std = 0.0;
        theta_noise_std = 0.0;
        max_range = 90.0;
        id_enabled = true;
    end
    methods
        function obj = LidarSensor()
            obj.gen = util.MT19937();
        end
        function reset(obj)
            obj.gen = util.MT19937();
        end
        function setLidarNoiseStd(obj, range_std, theta_std)
            obj.range_noise_std = range_std;
            obj.theta_noise_std = theta_std;
        end
        function setLidarMaxRange(obj, r), obj.max_range = r; end
        function setLidarDAEnabled(obj, e), obj.id_enabled = e; end

        function meas = generateLidarMeasurements(obj, sensor_x, sensor_y, sensor_yaw, map)
            % Returns a struct array with fields range, theta (rad, body frame), id (-1 if DA disabled)
            meas = struct('range', {}, 'theta', {}, 'id', {});
            dtheta = util.newNormalDist();
            drange = util.newNormalDist();
            dx_all = map.x - sensor_x;
            dy_all = map.y - sensor_y;
            range_all = sqrt(dx_all .* dx_all + dy_all .* dy_all);
            for k = find(range_all < obj.max_range)
                beacon_range = range_all(k);
                theta = util.wrapAngle(atan2(dy_all(k), dx_all(k)) - sensor_yaw);
                [nr, drange] = util.normalSample(obj.gen, drange, 0.0, obj.range_noise_std);
                [nt, dtheta] = util.normalSample(obj.gen, dtheta, 0.0, obj.theta_noise_std);
                m.range = abs(beacon_range + nr);
                m.theta = util.wrapAngle(theta + nt);
                if obj.id_enabled
                    m.id = map.id(k);
                else
                    m.id = -1;
                end
                meas(end + 1) = m; %#ok<AGROW>
            end
        end
    end
end
