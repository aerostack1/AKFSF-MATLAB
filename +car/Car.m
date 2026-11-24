classdef Car < handle
    % CAR  Simulated vehicle: bicycle model driven by a queue of motion commands (Car in car.h).
    properties
        model               % car.BicycleMotion
        commands = {};      % queued motion commands (structs from car.motionStraight/TurnTo/MoveTo)
        current = [];       % active command struct (empty = none)
    end
    methods
        function obj = Car()
            obj.model = car.BicycleMotion();
        end

        function reset(obj, x0, y0, psi0, V0)
            obj.model.reset(car.vehicleState(x0, y0, psi0, V0));
            obj.commands = {};
            obj.current = [];
        end

        function addVehicleCommand(obj, cmd)
            obj.commands{end + 1} = cmd;
        end

        function s = getVehicleState(obj)
            s = obj.model.current_state;
        end

        function update(obj, time, dt)
            % Start the next command
            if isempty(obj.current) && ~isempty(obj.commands)
                cmd = obj.commands{1};
                obj.commands(1) = [];
                cmd.start_time = time;
                cmd.vel = 0.0;
                cmd.steer = 0.0;
                obj.current = cmd;
            end

            % Run the command
            if ~isempty(obj.current)
                [cmd, complete] = runCommand(obj.current, time, obj.model.current_state);
                obj.model.steering_command = cmd.steer;
                obj.model.velocity_command = cmd.vel;
                if complete
                    obj.current = [];
                else
                    obj.current = cmd;
                end
            else
                obj.model.steering_command = 0.0;
                obj.model.velocity_command = 0.0;
            end

            obj.model.update(dt);
        end
    end
end

function [cmd, complete] = runCommand(cmd, time, state)
switch cmd.type
    case 'straight'
        cmd.vel = cmd.p2;
        cmd.steer = 0.0;
        complete = time > (cmd.start_time + cmd.p1);
    case 'turnto'
        cmd.vel = cmd.p2;
        angle_error = util.wrapAngle(cmd.p1 - state.psi);
        if util.hasSignBit(state.V), sgn = -1.0; else, sgn = 1.0; end
        cmd.steer = angle_error * sgn;
        complete = abs(angle_error) < 0.001;
    case 'moveto'
        cmd.vel = cmd.p3;
        delta_x = cmd.p1 - state.x;
        delta_y = cmd.p2 - state.y;
        range = sqrt(delta_x * delta_x + delta_y * delta_y);
        angle_command = atan2(delta_y, delta_x);
        if util.hasSignBit(state.V)
            psi = util.wrapAngle(state.psi - pi);
            sgn = -1.0;
        else
            psi = util.wrapAngle(state.psi - 0.0);
            sgn = 1.0;
        end
        angle_error = util.wrapAngle(angle_command - psi);
        cmd.steer = angle_error * sgn;
        complete = range < 5.0;
    otherwise
        error('car:Car', 'Unknown motion command type %s', cmd.type);
end
end
