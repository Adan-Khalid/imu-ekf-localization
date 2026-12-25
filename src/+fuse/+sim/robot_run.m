function run = robot_run(cfg, seed)
%ROBOT_RUN Simulate one robot run: truth, odometry, gyro and landmark sightings.
%   RUN = fuse.sim.robot_run(CFG, SEED) with CFG from config/robot_sim.json.
%   The robot drives a figure of eight at constant speed (two circles of
%   radius cfg.radius, turning left then right). Truth is integrated exactly
%   along arcs at cfg.fs Hz. Sensors:
%     wheel speed  v (1 + scale + slip) + white noise sigmaV; during a slip
%                  burst the wheels turn faster than the robot moves
%     wheel rate   w (1 + wheelRateScale) + white noise wheelRateNoise
%     gyro         w (1 + gyroScale) + bias + white noise (density Ng); the bias starts at
%                  N(0, sigmaB0^2) and follows a random walk of density Kg
%     landmarks    range and bearing with noise sigmaR, sigmaPhi, at
%                  cfg.landmarkRate Hz, within maxRange and +-fov/2 of the
%                  heading
%   Fields marked "mismatch" in the config (scale errors, slip) are effects
%   the filter does not model; they are zero in the correctly modelled case.
%   RUN has t, dt, x0, truth (N-by-4, last column the true gyro bias),
%   wheelSpeed, wheelRate, gyro, meas (rows [sample, landmark, r, phi]) and
%   landmarks.
s = RandStream('mt19937ar', 'Seed', seed);
dt = 1 / cfg.fs;
n = round(cfg.duration * cfg.fs) + 1;
t = (0:n - 1)' * dt;
v = cfg.speed * ones(n, 1);
period = 2 * pi * cfg.radius / cfg.speed;
w = (cfg.speed / cfg.radius) * sign(sin(pi * t / period) + eps);

x = zeros(n, 3);
x(1, :) = cfg.x0(:)';
for k = 2:n
    x(k, :) = arc_step(x(k - 1, :), v(k - 1), w(k - 1), dt);
end

nz = cfg.noise;
mm = cfg.mismatch;
bias = zeros(n, 1);
bias(1) = nz.sigmaB0 * randn(s);
bias(2:n) = bias(1) + cumsum(nz.Kg * sqrt(dt) * randn(s, n - 1, 1));
gyro = w * (1 + mm.gyroScale) + bias + nz.Ng * sqrt(cfg.fs) * randn(s, n, 1);
slip = zeros(n, 1);
hits = rand(s, n, 1) < mm.slipRate * dt; % drawn in every case, so runs stay paired
if any(hits)
    burst = conv(double(hits), ones(round(mm.slipDuration * cfg.fs), 1), 'same');
    slip = mm.slipFraction * double(burst > 0);
end
wheelSpeed = v .* (1 + mm.speedScale + slip) + nz.sigmaV * randn(s, n, 1);
wheelRate = w * (1 + mm.wheelRateScale) + nz.wheelRateNoise * randn(s, n, 1);

lms = reshape(cfg.landmarks, [], 2);
step = round(cfg.fs / cfg.landmarkRate);
meas = zeros(0, 4);
for k = step:step:n
    for j = 1:size(lms, 1)
        dx = lms(j, 1) - x(k, 1);
        dy = lms(j, 2) - x(k, 2);
        r = hypot(dx, dy);
        b = fuse.util.wrap(atan2(dy, dx) - x(k, 3));
        if r <= cfg.maxRange && abs(b) <= cfg.fovDeg / 2 * pi / 180
            zr = r + nz.sigmaR * randn(s);
            zb = fuse.util.wrap(b + nz.sigmaPhiDeg * pi / 180 * randn(s));
            meas(end + 1, :) = [k, j, zr, zb]; %#ok<AGROW>
        end
    end
end

run = struct('t', t, 'dt', dt, 'x0', [cfg.x0(:); 0], 'truth', [x, bias], ...
             'wheelSpeed', wheelSpeed, 'wheelRate', wheelRate, 'gyro', gyro, ...
             'meas', meas, 'landmarks', lms);
end

function xn = arc_step(x, v, w, dt)
%ARC_STEP Exact pose after DT on an arc of speed V and rate W.
th = x(3);
if abs(w) < 1e-9
    xn = [x(1) + v * dt * cos(th), x(2) + v * dt * sin(th), th];
else
    xn = [x(1) + v / w * (sin(th + w * dt) - sin(th)), ...
          x(2) - v / w * (cos(th + w * dt) - cos(th)), ...
          fuse.util.wrap(th + w * dt)];
end
end
