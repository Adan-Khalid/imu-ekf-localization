function flt = make_filter(cfg, qScale, rScale, x0True, seed)
%MAKE_FILTER Robot EKF settings from the simulation config.
%   FLT = fuse.robot.make_filter(CFG, QSCALE, RSCALE, X0TRUE, SEED) takes the
%   noise of config/robot_sim.json and multiplies the process noise
%   variances (wheel speed, gyro white noise, gyro bias walk) by QSCALE and
%   the measurement noise variances (range, bearing) by RSCALE; 1 and 1 is
%   the correctly set filter. The initial estimate is drawn from the initial
%   covariance P0 around the true initial state X0TRUE with its own random
%   stream SEED, so the starting error is consistent with P0. The gyro
%   supplies the yaw rate.
nz = cfg.noise;
kq = sqrt(qScale);
kr = sqrt(rScale);
flt.sigmaV = kq * nz.sigmaV;
flt.Ng = kq * nz.Ng;
flt.Kg = kq * nz.Kg;
flt.sigmaR = kr * nz.sigmaR;
flt.sigmaPhi = kr * nz.sigmaPhiDeg * pi / 180;
flt.useGyro = true;
P0 = diag([cfg.filter.sigmaPos0^2, cfg.filter.sigmaPos0^2, ...
           (cfg.filter.sigmaTheta0Deg * pi / 180)^2, nz.sigmaB0^2]);
flt.P0 = P0;
s = RandStream('mt19937ar', 'Seed', seed);
flt.x0 = x0True(:) + sqrt(diag(P0)) .* randn(s, 4, 1);
end
