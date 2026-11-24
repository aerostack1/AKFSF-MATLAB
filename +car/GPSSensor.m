classdef GPSSensor < handle
    % GPSSENSOR  2D GPS with Gaussian noise, random (0,0) error fixes and a GPS-denied zone (sensors.cpp).
    properties
        gen
        noise_std = 0.0;
        error_prob = 0.0;
        denied_x = 0.0;
        denied_y = 0.0;
        denied_range = -1.0;
    end
    methods
        function obj = GPSSensor()
            obj.gen = util.MT19937();
        end
        function reset(obj)
            obj.gen = util.MT19937();
        end
        function setGPSNoiseStd(obj, s), obj.noise_std = s; end
        function setGPSErrorProb(obj, p), obj.error_prob = p; end
        function setGPSDeniedZone(obj, x, y, r)
            obj.denied_x = x; obj.denied_y = y; obj.denied_range = r;
        end
        function meas = generateGPSMeasurement(obj, sensor_x, sensor_y)
            d = util.newNormalDist();
            [nx, d] = util.normalSample(obj.gen, d, 0.0, obj.noise_std);
            [ny, ~] = util.normalSample(obj.gen, d, 0.0, obj.noise_std);
            meas = struct('x', sensor_x + nx, 'y', sensor_y + ny);
            if util.uniformReal(obj.gen, 0.0, 1.0) < obj.error_prob
                meas.x = 0; meas.y = 0;
            end
            delta_x = sensor_x - obj.denied_x;
            delta_y = sensor_y - obj.denied_y;
            range = sqrt(delta_x * delta_x + delta_y * delta_y);
            if range < obj.denied_range
                meas.x = 0; meas.y = 0;
            end
        end
    end
end
