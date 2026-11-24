function pts = transformPoints(pts, offset, angle)
% TRANSFORMPOINTS  Rotate 2 x N points by angle (rad) then translate by offset [x; y].
c = cos(angle);
s = sin(angle);
pts = [c, -s; s, c] * pts;
pts(1, :) = pts(1, :) + offset(1);
pts(2, :) = pts(2, :) + offset(2);
end
