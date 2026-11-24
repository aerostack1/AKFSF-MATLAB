classdef GnssSensor3D < handle
    % GNSSSENSOR3D  GNSS position fixes in LCI with noise, multipath outliers and optional CoCom lockout
    % (GnssSensor3D in rocket_sensors.cpp). The receiver reports its own 1-sigma accuracy but does NOT
    % know when a fix is a multipath outlier - the filter must catch those.
    properties (Constant)
        SEED = 1001;   % separate seeds so the sensors' noise sequences are independent and repeatable
    end
    properties
        gen
        noise_std = 5.0;
        bad_fix_prob = 0.0;
        bad_fix_std = 300.0;
        cocom_limit = false;
    end
    methods
        function obj = GnssSensor3D()
            obj.gen = util.MT19937(rocket.GnssSensor3D.SEED);
        end
        function reset(obj)
            obj.gen = util.MT19937(rocket.GnssSensor3D.SEED);
        end
        function setNoiseStd(obj, s), obj.noise_std = s; end
        function setBadFixProbability(obj, p), obj.bad_fix_prob = p; end
        function setBadFixStd(obj, s), obj.bad_fix_std = s; end
        function setCocomLimit(obj, e), obj.cocom_limit = e; end

        function [valid, meas] = generateMeasurement(obj, true_position, altitude, earth_relative_speed)
            % Returns valid = false (no output) when locked out by the CoCom limit:
            % altitude above 18 km AND speed above 515 m/s. meas.position (3x1, m), meas.reported_std (m).
            meas = struct('position', zeros(3, 1), 'reported_std', obj.noise_std);
            if obj.cocom_limit && altitude > 18000.0 && earth_relative_speed > 515.0
                valid = false;
                return;
            end
            valid = true;
            % C++ Eigen::Vector3d(noise(g), noise(g), noise(g)): GCC evaluates the arguments right to left
            meas.position = true_position + obj.draw3(obj.noise_std);
            if util.uniformReal(obj.gen, 0.0, 1.0) < obj.bad_fix_prob
                meas.position = meas.position + obj.draw3(obj.bad_fix_std);
            end
        end
    end
    methods (Access = private)
        function v = draw3(obj, sigma)
            d = util.newNormalDist();
            [vz, d] = util.normalSample(obj.gen, d, 0.0, sigma);
            [vy, d] = util.normalSample(obj.gen, d, 0.0, sigma);
            vx = util.normalSample(obj.gen, d, 0.0, sigma);
            v = [vx; vy; vz];
        end
    end
end
