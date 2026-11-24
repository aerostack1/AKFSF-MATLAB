classdef GyroSensor < handle
    % GYROSENSOR  Yaw-rate gyro with Gaussian noise and constant bias (sensors.cpp).
    properties
        gen
        noise_std = 0.0;
        bias = 0.0;
    end
    methods
        function obj = GyroSensor()
            obj.gen = util.MT19937();
        end
        function reset(obj)
            obj.gen = util.MT19937();
        end
        function setGyroNoiseStd(obj, s), obj.noise_std = s; end
        function setGyroBias(obj, b), obj.bias = b; end
        function meas = generateGyroMeasurement(obj, sensor_yaw_rate)
            n = util.normalSample(obj.gen, util.newNormalDist(), 0.0, obj.noise_std);
            meas = struct('psi_dot', sensor_yaw_rate + obj.bias + n);
        end
    end
end
