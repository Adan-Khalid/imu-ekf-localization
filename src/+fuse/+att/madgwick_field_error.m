function [f, J] = madgwick_field_error(q, m, bx, bz)
%MADGWICK_FIELD_ERROR Magnetic field error and Jacobian of the Madgwick filter.
%   [F, J] = fuse.att.madgwick_field_error(Q, M, BX, BZ): F = R(Q)' * B - M'
%   with the reference field B = [BX 0 BZ]' in the north-west-up frame
%   (horizontal and vertical parts of the measured field), and J its 3-by-4
%   Jacobian with respect to [q0 q1 q2 q3].
q0 = q(1);
q1 = q(2);
q2 = q(3);
q3 = q(4);
f = [2 * bx * (0.5 - q2 * q2 - q3 * q3) + 2 * bz * (q1 * q3 - q0 * q2) - m(1); ...
     2 * bx * (q1 * q2 - q0 * q3) + 2 * bz * (q0 * q1 + q2 * q3) - m(2); ...
     2 * bx * (q0 * q2 + q1 * q3) + 2 * bz * (0.5 - q1 * q1 - q2 * q2) - m(3)];
J = [-2 * bz * q2, 2 * bz * q3, -4 * bx * q2 - 2 * bz * q0, -4 * bx * q3 + 2 * bz * q1; ...
     -2 * bx * q3 + 2 * bz * q1, 2 * bx * q2 + 2 * bz * q0, 2 * bx * q1 + 2 * bz * q3, ...
     -2 * bx * q0 + 2 * bz * q2; ...
     2 * bx * q2, 2 * bx * q3 - 4 * bz * q1, 2 * bx * q0 - 4 * bz * q2, 2 * bx * q1];
end
