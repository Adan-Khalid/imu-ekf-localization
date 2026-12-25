function est = run_ekf(run, flt)
%RUN_EKF Robot EKF over one run: odometry and gyro prediction, landmark updates.
%   EST = fuse.robot.run_ekf(RUN, FLT) for a run from fuse.sim.robot_run (or
%   fuse.data.read_utias) and filter settings FLT:
%     sigmaV   wheel speed noise per sample (m/s)
%     Ng       gyro white noise density (rad/s/sqrt(Hz))
%     Kg       gyro bias random walk (rad/s/sqrt(s))
%     sigmaR   range noise (m), sigmaPhi bearing noise (rad)
%     P0       initial covariance (4-by-4), x0 initial state (4-by-1)
%     useGyro  true: yaw rate from the gyro; false: from the wheels (then
%              Ng is the yaw-rate noise density of the wheel rate and the
%              bias state is held at zero)
%     gate     NIS gate for landmark updates (optional, default Inf)
%   EST has x (N-by-4), P (4-by-4-by-N) and nis (one value per landmark
%   measurement, with its sample index in nisIdx).
n = numel(run.t);
dt = run.dt;
gate = Inf;
if isfield(flt, 'gate')
    gate = flt.gate;
end
x = flt.x0(:);
P = flt.P0;
R = diag([flt.sigmaR^2, flt.sigmaPhi^2]);
Qu = diag([flt.sigmaV^2, flt.Ng^2 / dt]);
Qb = diag([0, 0, 0, flt.Kg^2 * dt]);
if flt.useGyro
    yawRate = run.gyro;
else
    yawRate = run.wheelRate;
    x(4) = 0;
    P(4, :) = 0;
    P(:, 4) = 0;
    Qb(4, 4) = 0;
end
est.x = zeros(n, 4);
est.P = zeros(4, 4, n);
nMeas = size(run.meas, 1);
est.nis = nan(nMeas, 1);
est.nisIdx = zeros(nMeas, 1);
j = 1;
for k = 1:n
    if k > 1
        [x, F, G] = fuse.robot.motion(x, run.wheelSpeed(k - 1), yawRate(k - 1), dt);
        x(3) = fuse.util.wrap(x(3));
        P = F * P * F' + G * Qu * G' + Qb;
    end
    while j <= nMeas && run.meas(j, 1) == k
        lm = run.landmarks(run.meas(j, 2), :);
        [x, P, est.nis(j)] = fuse.robot.ekf_update(x, P, run.meas(j, 3:4)', lm, R, gate);
        est.nisIdx(j) = k;
        j = j + 1;
    end
    est.x(k, :) = x';
    est.P(:, :, k) = P;
end
end
