function q = gyro_only(gyr, fs, q0)
%GYRO_ONLY Orientation by integrating the gyro alone (baseline).
%   Q = fuse.att.gyro_only(GYR, FS, Q0) integrates the N-by-3 angular rate
%   GYR (rad/s, sensor frame) sampled at FS Hz from the initial
%   sensor-to-earth quaternion Q0. Each step applies the exact rotation of
%   the current sample: q(k) = q(k-1) * exp(gyr(k) / FS).
n = size(gyr, 1);
dq = fuse.quat.from_rotvec(gyr / fs);
q = zeros(n, 4);
qk = q0;
q(1, :) = qk;
for k = 2:n
    qk = fuse.quat.multiply(qk, dq(k, :));
    qk = qk / norm(qk);
    q(k, :) = qk;
end
end
