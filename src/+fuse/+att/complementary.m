function q = complementary(acc, gyr, mag, fs, tau, q0, tauMag)
%COMPLEMENTARY Complementary attitude filter on quaternions.
%   Q = fuse.att.complementary(ACC, GYR, MAG, FS, TAU, Q0, TAUMAG) integrates
%   the gyro and, at every sample, turns the estimate a fraction
%   k = dt / (TAU + dt) of the way towards the tilt given by the
%   accelerometer: a first-order low-pass on the accelerometer tilt and a
%   high-pass on the gyro, crossing over at 1 / (2 pi TAU). With a
%   magnetometer (MAG not empty) the heading is pulled the same way towards
%   magnetic north (+y of the east-north-up frame) with time constant
%   TAUMAG (default TAU). Inputs are N-by-3 in the sensor frame.
if nargin < 7
    tauMag = tau;
end
dt = 1 / fs;
ka = dt / (tau + dt);
km = dt / (tauMag + dt);
useMag = ~isempty(mag);
n = size(gyr, 1);
dq = fuse.quat.from_rotvec(gyr * dt);
q = zeros(n, 4);
qk = q0;
q(1, :) = qk;
for k = 2:n
    qk = fuse.quat.multiply(qk, dq(k, :));
    a = acc(k, :);
    na = norm(a);
    if na > 0
        ge = fuse.quat.rotate(qk, a / na);
        ax = [ge(2), -ge(1), 0];
        s = norm(ax);
        if s > 1e-12
            corr = fuse.quat.from_rotvec(ax / s * (atan2(s, ge(3)) * ka));
            qk = fuse.quat.multiply(corr, qk);
        end
    end
    if useMag && norm(mag(k, :)) > 0
        me = fuse.quat.rotate(qk, mag(k, :));
        d = fuse.util.wrap(pi / 2 - atan2(me(2), me(1))) * km;
        qk = fuse.quat.multiply([cos(d / 2), 0, 0, sin(d / 2)], qk);
    end
    qk = qk / norm(qk);
    q(k, :) = qk;
end
end
