function [f, J] = madgwick_gravity_error(q, a)
%MADGWICK_GRAVITY_ERROR Gravity error and Jacobian of the Madgwick filter.
%   [F, J] = fuse.att.madgwick_gravity_error(Q, A): F = R(Q)' * [0 0 1]' - A'
%   (predicted minus measured unit gravity in the sensor frame) and J its
%   3-by-4 Jacobian with respect to [q0 q1 q2 q3].
q0 = q(1);
q1 = q(2);
q2 = q(3);
q3 = q(4);
f = [2 * (q1 * q3 - q0 * q2) - a(1); ...
     2 * (q0 * q1 + q2 * q3) - a(2); ...
     2 * (0.5 - q1 * q1 - q2 * q2) - a(3)];
J = [-2 * q2, 2 * q3, -2 * q0, 2 * q1; ...
     2 * q1, 2 * q0, 2 * q3, 2 * q2; ...
     0, -4 * q1, -4 * q2, 0];
end
