function cmd = motionMoveTo(command_x, command_y, command_velocity)
% MOTIONMOVETO  Drive to a point at a velocity, done within 5 m (MotionCommandMoveTo in car.h).
cmd = struct('type', 'moveto', 'p1', command_x, 'p2', command_y, 'p3', command_velocity);
end
