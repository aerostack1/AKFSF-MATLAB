classdef BicycleMotion < handle
    % BICYCLEMOTION  Kinematic bicycle model of the car (BicycleMotion in car.h).
    properties
        current_state
        initial_state
        steering_command = 0.0;
        velocity_command = 0.0;
        wheel_base = 4.0;
        max_velocity = 28.0;
        max_acceleration = 2.0;
        max_steering = 0.8;
    end
    methods
        function obj = BicycleMotion(x0, y0, psi0, V0)
            if nargin < 4
                x0 = 0; y0 = 0; psi0 = 0; V0 = 0;
            end
            obj.initial_state = car.vehicleState(x0, y0, psi0, V0);
            obj.reset();
        end

        function reset(obj, state)
            if nargin > 1
                obj.initial_state = state;
            end
            obj.current_state = obj.initial_state;
            obj.steering_command = obj.initial_state.steering;
            obj.velocity_command = obj.initial_state.V;
        end

        function update(obj, dt)
            s = obj.current_state;
            cosPsi = cos(s.psi);
            sinPsi = sin(s.psi);
            x = s.x + s.V * cosPsi * dt;
            y = s.y + s.V * sinPsi * dt;

            accel = obj.velocity_command - s.V;
            if accel > obj.max_acceleration, accel = obj.max_acceleration; end
            if accel < -obj.max_acceleration, accel = -obj.max_acceleration; end

            steer = obj.steering_command;
            if steer > obj.max_steering, steer = obj.max_steering; end
            if steer < -obj.max_steering, steer = -obj.max_steering; end

            vel = s.V + accel * dt;
            if vel > obj.max_velocity, vel = obj.max_velocity; end
            if vel < -obj.max_velocity, vel = -obj.max_velocity; end

            psi_dot = s.V * steer / obj.wheel_base;
            psi = util.wrapAngle(s.psi + psi_dot * dt);
            obj.current_state = car.vehicleState(x, y, psi, vel, psi_dot, steer);
        end

        function setSteeringCmd(obj, steer)
            obj.steering_command = steer;
        end

        function setVelocityCmd(obj, vel)
            obj.velocity_command = vel;
        end

        function s = getVehicleState(obj)
            s = obj.current_state;
        end
    end
end
