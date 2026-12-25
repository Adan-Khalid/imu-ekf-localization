function [z, H] = range_bearing(x, lm)
%RANGE_BEARING Range and bearing to a landmark, with the Jacobian.
%   [Z, H] = fuse.robot.range_bearing(X, LM) for the state
%   X = [px; py; theta; bg] and a landmark LM = [lx, ly]:
%       r = sqrt(dx^2 + dy^2),  phi = wrap(atan2(dy, dx) - theta),
%   with dx = lx - px, dy = ly - py. H = dZ/dX is 2-by-4.
dx = lm(1) - x(1);
dy = lm(2) - x(2);
q = dx^2 + dy^2;
r = sqrt(q);
z = [r; fuse.util.wrap(atan2(dy, dx) - x(3))];
H = [-dx / r, -dy / r, 0, 0; ...
     dy / q, -dx / q, -1, 0];
end
