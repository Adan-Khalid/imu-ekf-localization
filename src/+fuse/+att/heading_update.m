function [nu, H] = heading_update(q, m)
%HEADING_UPDATE Heading innovation of the magnetometer and its Jacobian.
%   [NU, H] = fuse.att.heading_update(Q, M) for the sensor-to-earth
%   quaternion Q (east-north-up) and a magnetometer sample M (1-by-3,
%   sensor frame). With m_e = R(Q) M, the heading of the horizontal field
%   is psi = atan2(m_e(2), m_e(1)), which is pi/2 (north) at the true
%   orientation, so NU = wrap(pi/2 - psi). With the true orientation
%   Q * exp(dtheta), m_e changes by -R(Q) skew(M) dtheta, which gives
%       NU = H dtheta,  H = [m_e(2), -m_e(1), 0] R(Q) skew(M) / (m_e(1)^2 + m_e(2)^2)
%   (1-by-3). With a dipping field a tilt error also moves psi, and H keeps
%   that coupling.
R = fuse.quat.to_rotm(q);
mk = m(:);
me = R * mk;
nu = fuse.util.wrap(pi / 2 - atan2(me(2), me(1)));
S = [0, -mk(3), mk(2); mk(3), 0, -mk(1); -mk(2), mk(1), 0];
H = [me(2), -me(1), 0] * R * S / (me(1)^2 + me(2)^2);
end
