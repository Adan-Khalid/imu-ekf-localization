function [xn, F, G] = motion(x, v, w, dt)
%MOTION Robot motion model with its Jacobians.
%   [XN, F, G] = fuse.robot.motion(X, V, W, DT) moves the state
%   X = [px; py; theta; bg] one step with the wheel speed V (m/s) and the gyro
%   yaw rate W (rad/s), using the bias-corrected rate u = W - bg and the
%   midpoint heading th = theta + u DT / 2:
%       px' = px + V DT cos(th),  py' = py + V DT sin(th),
%       theta' = theta + u DT,    bg' = bg.
%   F = dXN/dX (4-by-4) and G = dXN/d[V, W] (4-by-2), so that noise on the
%   wheel speed and the gyro rate maps into the state as G * Qu * G'.
u = w - x(4);
th = x(3) + 0.5 * u * dt;
c = cos(th);
s = sin(th);
xn = [x(1) + v * dt * c; x(2) + v * dt * s; x(3) + u * dt; x(4)];
F = [1, 0, -v * dt * s, 0.5 * v * dt^2 * s; ...
     0, 1, v * dt * c, -0.5 * v * dt^2 * c; ...
     0, 0, 1, -dt; ...
     0, 0, 0, 1];
G = [dt * c, -0.5 * v * dt^2 * s; ...
     dt * s, 0.5 * v * dt^2 * c; ...
     0, dt; ...
     0, 0];
end
