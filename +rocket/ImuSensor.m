classdef ImuSensor < handle
    % IMUSENSOR  3-axis gyro + 3-axis accelerometer with white noise and constant bias (ImuSensor in
    % rocket_sensors.cpp). Inputs are the truth averaged over the IMU interval (delta-theta / delta-v).
    % The accelerometer measures specific force (thrust + drag), not gravity.
    properties (Constant)
        SEED = 2002;
    end
    properties
        gen
        gyro_noise_std = 0.0;
        accel_noise_std = 0.0;
        gyro_bias = zeros(3, 1);
        accel_bias = zeros(3, 1);
    end
    methods
        function obj = ImuSensor()
            obj.gen = util.MT19937(rocket.ImuSensor.SEED);
        end
        function reset(obj)
            obj.gen = util.MT19937(rocket.ImuSensor.SEED);
        end
        function setGyroNoiseStd(obj, s), obj.gyro_noise_std = s; end
        function setGyroBias(obj, b), obj.gyro_bias = b(:); end
        function setAccelNoiseStd(obj, s), obj.accel_noise_std = s; end
        function setAccelBias(obj, b), obj.accel_bias = b(:); end

        function meas = generateMeasurement(obj, true_body_rate, true_specific_force)
            % meas.body_rate (rad/s, body), meas.specific_force (m/s^2, body)
            meas = struct();
            meas.body_rate = true_body_rate + obj.gyro_bias + obj.draw3(obj.gyro_noise_std);
            meas.specific_force = true_specific_force + obj.accel_bias + obj.draw3(obj.accel_noise_std);
        end
    end
    methods (Access = private)
        function v = draw3(obj, sigma)
            % C++ Eigen::Vector3d(n(g), n(g), n(g)) with a fresh distribution: arguments drawn right to left
            d = util.newNormalDist();
            [vz, d] = util.normalSample(obj.gen, d, 0.0, sigma);
            [vy, d] = util.normalSample(obj.gen, d, 0.0, sigma);
            vx = util.normalSample(obj.gen, d, 0.0, sigma);
            v = [vx; vy; vz];
        end
    end
end
