function e2 = attitude_nees(qEst, Ptheta, qRef, mode)
%ATTITUDE_NEES NEES of the attitude EKF against a reference orientation.
%   E2 = fuse.eval.attitude_nees(QEST, PTHETA, QREF, MODE) with the filter's
%   attitude covariance PTHETA (3-by-3-by-N, sensor-frame error where the
%   truth is qEst * exp(dtheta)).
%     MODE 'full'        dtheta = log(conj(qEst) * qRef), 3 degrees of freedom
%     MODE 'inclination' the error expressed in the earth frame,
%                        phi = R(qEst) dtheta, keeping only its horizontal
%                        part (x, y): the tilt of the vertical, 2 degrees of
%                        freedom, free of any heading offset
dtheta = fuse.quat.to_rotvec(fuse.quat.multiply(fuse.quat.conjugate(qEst), qRef));
n = size(qEst, 1);
e2 = zeros(n, 1);
switch mode
    case 'full'
        for k = 1:n
            e = dtheta(k, :)';
            e2(k) = e' * (Ptheta(:, :, k) \ e);
        end
    case 'inclination'
        for k = 1:n
            R = fuse.quat.to_rotm(qEst(k, :));
            phi = R * dtheta(k, :)';
            Pe = R * Ptheta(:, :, k) * R';
            e = phi(1:2);
            e2(k) = e' * (Pe(1:2, 1:2) \ e);
        end
    otherwise
        error('fuse:eval:mode', 'Unknown mode "%s".', mode);
end
end
