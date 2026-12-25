function q = madgwick(acc, gyr, mag, fs, beta, q0, variant)
%MADGWICK Gradient-descent attitude filter (Madgwick 2010 report, ICORR 2011).
%   Q = fuse.att.madgwick(ACC, GYR, MAG, FS, BETA, Q0) integrates the gyro
%   rate and subtracts BETA times the normalised gradient of the error
%   between the predicted and measured gravity direction (and, when MAG is
%   not empty, magnetic field direction). The gradient is J' * f with f the
%   error vector and J its Jacobian (madgwick_gravity_error,
%   madgwick_field_error). The magnetic version works in the north-west-up
%   frame of the paper; input and output are converted so that Q0 and Q are
%   sensor-to-earth quaternions in the east-north-up frame.
%
%   VARIANT (optional):
%     'paper'          the 2010 report (default): reference field
%                      bx = |h_xy|, bz = h_z with h = R(q) m, and the error
%                      of sample k evaluated at the estimate of step k-1
%     'original_code'  as 'paper' with half the reference field, as in the
%                      later open-source C code that the BROAD benchmark used
%                      for its published results; only for reproducing them
%     'predict_first'  as 'paper', but the gyro step is applied first and the
%                      error of sample k is evaluated at that prediction
%   In 'paper' order the estimate compared with sample k is one sample old,
%   so in fast rotation the filter leads the truth by up to |w| / FS (about
%   0.6 deg at 1 rad/s and 100 Hz) even without noise; 'predict_first'
%   removes that lag and is used as an ablation only.
if nargin < 7
    variant = 'paper';
end
fieldScale = 1;
if strcmp(variant, 'original_code')
    fieldScale = 0.5;
end
predictFirst = strcmp(variant, 'predict_first');
dt = 1 / fs;
useMag = ~isempty(mag);
rz = [cos(pi / 4), 0, 0, sin(pi / 4)];
if useMag
    qk = fuse.quat.multiply(fuse.quat.conjugate(rz), q0);
else
    qk = q0;
end
n = size(gyr, 1);
q = zeros(n, 4);
q(1, :) = qk;
for k = 2:n
    qdot = 0.5 * fuse.quat.multiply(qk, [0, gyr(k, :)]);
    if predictFirst
        qk = qk + qdot * dt;
        qk = qk / norm(qk);
        qdot = zeros(1, 4);
    end
    a = acc(k, :);
    na = norm(a);
    if na > 0
        [f, J] = fuse.att.madgwick_gravity_error(qk, a / na);
        grad = J' * f;
        if useMag && norm(mag(k, :)) > 0
            m = mag(k, :) / norm(mag(k, :));
            h = fuse.quat.rotate(qk, m);
            [fb, Jb] = fuse.att.madgwick_field_error(qk, m, fieldScale * hypot(h(1), h(2)), ...
                                                     fieldScale * h(3));
            grad = grad + Jb' * fb;
        end
        ng = norm(grad);
        if ng > 0
            qdot = qdot - beta * (grad' / ng);
        end
    end
    qk = qk + qdot * dt;
    qk = qk / norm(qk);
    q(k, :) = qk;
end
if useMag
    q = fuse.quat.multiply(rz, q);
end
end
