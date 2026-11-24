function cmd = motionStraight(command_time, command_velocity)
% MOTIONSTRAIGHT  Drive straight at a velocity for a time (MotionCommandStraight in car.h).
cmd = struct('type', 'straight', 'p1', command_time, 'p2', command_velocity, 'p3', 0.0);
end
