function [heading, inclination, total, qd] = attitude_errors(qEst, qRef)
%ATTITUDE_ERRORS Heading, inclination and total orientation error (rad).
%   [HEADING, INCLINATION, TOTAL, QD] = fuse.eval.attitude_errors(QEST, QREF)
%   for sensor-to-earth quaternions (N-by-4), with the definitions of the
%   BROAD benchmark (Laidig et al., 2021): the error in the earth frame is
%   qd = qEst * conj(qRef);
%       heading     = 2 atan(|qd_z / qd_w|)     (rotation about the vertical)
%       inclination = 2 acos(sqrt(qd_w^2 + qd_z^2))   (tilt of the vertical)
%       total       = 2 acos(|qd_w|)
%   A sample with a missing reference (NaN) gives NaN in all three errors.
%   The clamp keeps NaN: min(NaN, 1) alone would return 1, which turns a
%   missing reference into an error of zero.
qd = fuse.quat.multiply(fuse.quat.unit(qEst), fuse.quat.conjugate(fuse.quat.unit(qRef)));
qd = fuse.quat.unit(qd);
heading = 2 * atan(abs(qd(:, 4) ./ qd(:, 1)));
inclination = 2 * acos(min(sqrt(qd(:, 1).^2 + qd(:, 4).^2), 1, 'includenan'));
total = 2 * acos(min(abs(qd(:, 1)), 1, 'includenan'));
end
