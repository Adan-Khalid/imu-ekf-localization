function x = dead_reckon(run, source)
%DEAD_RECKON Pose from odometry alone (baselines).
%   X = fuse.robot.dead_reckon(RUN, SOURCE) integrates the wheel speed with
%   the yaw rate from SOURCE: 'wheels' (odometry only) or 'gyro' (odometry
%   plus gyro, no bias estimate). X is N-by-3 [px, py, theta], starting from
%   the true initial pose run.x0.
n = numel(run.t);
switch source
    case 'wheels'
        yawRate = run.wheelRate;
    case 'gyro'
        yawRate = run.gyro;
    otherwise
        error('fuse:robot:source', 'Unknown source "%s".', source);
end
x = zeros(n, 3);
s = [run.x0(1:3); 0];
x(1, :) = s(1:3)';
for k = 2:n
    s = fuse.robot.motion(s, run.wheelSpeed(k - 1), yawRate(k - 1), run.dt);
    x(k, :) = s(1:3)';
end
end
