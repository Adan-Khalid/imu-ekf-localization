function q = from_rotvec(v)
%FROM_ROTVEC Quaternion of a rotation vector (exponential map).
%   Q = fuse.quat.from_rotvec(V) for an N-by-3 array of rotation vectors
%   (axis times angle, rad). Exact for every angle; a Taylor series is used
%   below 1e-8 rad.
angle = sqrt(sum(v.^2, 2));
half = 0.5 * angle;
s = 0.5 * ones(size(angle));
big = angle > 1e-8;
s(big) = sin(half(big)) ./ angle(big);
s(~big) = 0.5 - angle(~big).^2 / 48;
q = [cos(half), v .* s];
end
