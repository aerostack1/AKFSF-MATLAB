function cmd = motionTurnTo(command_heading, command_velocity)
% MOTIONTURNTO  Turn to a heading (rad) at a velocity (MotionCommandTurnTo in car.h).
cmd = struct('type', 'turnto', 'p1', command_heading, 'p2', command_velocity, 'p3', 0.0);
end
