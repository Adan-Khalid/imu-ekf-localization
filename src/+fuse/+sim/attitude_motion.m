function sim = attitude_motion(cfg, seed)
%ATTITUDE_MOTION Simulated IMU on a rotating body, with known orientation.
%   SIM = fuse.sim.attitude_motion(CFG, SEED). The body rotates with a smooth
%   angular rate (a sum of sinusoids per axis, amplitude cfg.rateAmpDeg) and
%   no linear acceleration, from the identity orientation. The truth is
%   integrated exactly. Measurements, all in the sensor frame:
%     gyr = w + b + white noise (Ng), b = b0 + random walk (Kb)
%     acc = R' [0 0 g] + white noise (Na)       (specific force at rest: up)
%     mag = R' m_earth + white noise (Nm), m_earth points north and down
%   Noise-free when every noise value is zero. SIM has t, fs, q (N-by-4
%   truth), gyr, acc, mag, bias.
s = RandStream('mt19937ar', 'Seed', seed);
fs = cfg.fs;
dt = 1 / fs;
n = round(cfg.duration * fs) + 1;
t = (0:n - 1)' * dt;
w = zeros(n, 3);
for axisIdx = 1:3
    f = cfg.freqHz(axisIdx, :);
    ph = 2 * pi * rand(s, 1, numel(f));
    w(:, axisIdx) = sum(sin(2 * pi * t * f + ph), 2) / numel(f);
end
w = w * cfg.rateAmpDeg * pi / 180;
q = zeros(n, 4);
q(1, :) = [1, 0, 0, 0];
dq = fuse.quat.from_rotvec(w * dt);
for k = 2:n
    q(k, :) = fuse.quat.unit(fuse.quat.multiply(q(k - 1, :), dq(k, :)));
end
nz = cfg.noise;
bias = repmat(nz.b0(:)', n, 1) + cumsum(nz.Kb * sqrt(dt) * randn(s, n, 3), 1);
qc = fuse.quat.conjugate(q);
gEarth = [0, 0, cfg.g];
mEarth = cfg.magEarth(:)';
sim.t = t;
sim.fs = fs;
sim.q = q;
sim.bias = bias;
sim.gyr = w + bias + nz.Ng * sqrt(fs) * randn(s, n, 3);
sim.acc = fuse.quat.rotate(qc, gEarth) + nz.Na * sqrt(fs) * randn(s, n, 3);
sim.mag = fuse.quat.rotate(qc, mEarth) + nz.Nm * sqrt(fs) * randn(s, n, 3);
end
