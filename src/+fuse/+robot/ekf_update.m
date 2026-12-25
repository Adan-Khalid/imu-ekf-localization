function [x, P, nis, used] = ekf_update(x, P, z, lm, R, gate)
%EKF_UPDATE Range-bearing update of the robot EKF (Joseph form).
%   [X, P, NIS] = fuse.robot.ekf_update(X, P, Z, LM, R) with Z = [r; phi]
%   measured to the landmark LM = [lx, ly] and noise covariance R (2-by-2).
%   NIS is the normalised innovation squared, nu' * S^-1 * nu. A measurement
%   whose NIS exceeds GATE (default Inf) is not used (USED = false), which
%   rejects gross outliers such as misread landmark labels.
if nargin < 6
    gate = Inf;
end
[zh, H] = fuse.robot.range_bearing(x, lm);
nu = z - zh;
nu(2) = fuse.util.wrap(nu(2));
S = H * P * H' + R;
nis = nu' * (S \ nu);
used = nis <= gate;
if ~used
    return
end
K = (P * H') / S;
x = x + K * nu;
x(3) = fuse.util.wrap(x(3));
A = eye(numel(x)) - K * H;
P = A * P * A' + K * R * K';
P = (P + P') / 2;
end
