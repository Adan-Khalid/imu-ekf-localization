function out = ekf(acc, gyr, mag, fs, prm, q0)
%EKF Multiplicative (error-state) extended Kalman filter for attitude.
%   OUT = fuse.att.ekf(ACC, GYR, MAG, FS, PRM, Q0) estimates the
%   sensor-to-earth quaternion q (east-north-up) and the gyro bias b. The
%   covariance P is kept on the 6-element error x = [dtheta; db], where the
%   true orientation is q * exp(dtheta) (dtheta in the sensor frame).
%
%   Prediction with w = gyr - b:   q <- q * exp(w dt)
%       Phi = [exp(-w dt), -I dt; 0, I],  Q = blkdiag(Ng^2 dt I, Kb^2 dt I)
%   Accelerometer update (gravity direction, sensor frame):
%       z = a / |a|,  h = R(q)' e_z,  H = [skew(h), 0],
%       R = (Na^2 fs + accExtra^2) / g^2 * I
%   Magnetometer update (MAG not empty; heading of the field only):
%       nu = wrap(pi/2 - atan2(m_e(2), m_e(1))),  m_e = R(q) m,
%       H = [[m_e(2), -m_e(1), 0] R(q) skew(m) / (m_e(1)^2 + m_e(2)^2), 0 0 0],
%       R = sigmaPsi^2 (fuse.att.heading_update). The first block is the
%       full derivative of the heading with respect to dtheta: with a
%       dipping field, a tilt error also moves the measured heading, and
%       this H includes that coupling.
%   Updates use the Joseph form and reset q and b afterwards.
%
%   PRM fields (defaults in fill_defaults): Ng (gyro white noise,
%   rad/s/sqrt(Hz)), Kb (bias random walk, rad/s/sqrt(s)), Na
%   (accelerometer white noise, m/s^2/sqrt(Hz)), accExtra (extra
%   accelerometer noise for motion, m/s^2), sigmaPsi (rad), sigmaTheta0
%   (rad), sigmaB0 (rad/s), b0 (1-by-3 initial bias), g (m/s^2), gate (skip
%   the accelerometer when ||a| - g| exceeds it, m/s^2).
%   OUT has q (N-by-4), b (N-by-3) and Ptheta (3-by-3-by-N, attitude block).
prm = fill_defaults(prm);
dt = 1 / fs;
useMag = ~isempty(mag);
n = size(gyr, 1);
I3 = eye(3);
Z3 = zeros(3);
I6 = eye(6);
P = blkdiag(prm.sigmaTheta0^2 * I3, prm.sigmaB0^2 * I3);
Qd = blkdiag(prm.Ng^2 * dt * I3, prm.Kb^2 * dt * I3);
Racc = (prm.Na^2 * fs + prm.accExtra^2) / prm.g^2 * I3;
Rpsi = prm.sigmaPsi^2;
qk = q0;
bk = prm.b0;
out.q = zeros(n, 4);
out.b = zeros(n, 3);
out.Ptheta = zeros(3, 3, n);
for k = 1:n
    if k > 1
        dq = fuse.quat.from_rotvec((gyr(k, :) - bk) * dt);
        qk = fuse.quat.multiply(qk, dq);
        Phi = [fuse.quat.to_rotm(dq)', -I3 * dt; Z3, I3];
        P = Phi * P * Phi' + Qd;
    end
    a = acc(k, :);
    na = norm(a);
    if na > 0 && abs(na - prm.g) <= prm.gate
        R = fuse.quat.to_rotm(qk);
        h = R(3, :);
        H = [skew(h), Z3];
        nu = (a / na - h)';
        [qk, bk, P] = correct(qk, bk, P, H, nu, Racc, I6);
    end
    if useMag && norm(mag(k, :)) > 0
        [nu, Hpsi] = fuse.att.heading_update(qk, mag(k, :));
        H = [Hpsi, 0, 0, 0];
        [qk, bk, P] = correct(qk, bk, P, H, nu, Rpsi, I6);
    end
    out.q(k, :) = qk;
    out.b(k, :) = bk;
    out.Ptheta(:, :, k) = P(1:3, 1:3);
end
end

function [q, b, P] = correct(q, b, P, H, nu, R, I6)
%CORRECT Kalman update in Joseph form and reset of the nominal state.
S = H * P * H' + R;
K = (P * H') / S;
dx = K * nu;
q = fuse.quat.multiply(q, fuse.quat.from_rotvec(dx(1:3)'));
q = q / norm(q);
b = b + dx(4:6)';
A = I6 - K * H;
P = A * P * A' + K * R * K';
P = (P + P') / 2;
end

function S = skew(v)
%SKEW Cross-product matrix: skew(v) * u = cross(v, u).
S = [0, -v(3), v(2); v(3), 0, -v(1); -v(2), v(1), 0];
end

function prm = fill_defaults(prm)
%FILL_DEFAULTS Default values for missing parameters.
d = struct('Ng', 1e-4, 'Kb', 1e-5, 'Na', 1.5e-3, 'accExtra', 0, ...
           'sigmaPsi', 0.05, 'sigmaTheta0', 0.05, 'sigmaB0', 0.01, ...
           'g', 9.81, 'gate', Inf, 'b0', [0, 0, 0]);
names = fieldnames(d);
for i = 1:numel(names)
    if ~isfield(prm, names{i})
        prm.(names{i}) = d.(names{i});
    end
end
end
