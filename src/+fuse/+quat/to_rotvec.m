function v = to_rotvec(q)
%TO_ROTVEC Rotation vector of a unit quaternion (logarithmic map).
%   V = fuse.quat.to_rotvec(Q) returns the shortest rotation, angle in
%   [0, pi], as an N-by-3 array.
q(q(:, 1) < 0, :) = -q(q(:, 1) < 0, :);
s = sqrt(sum(q(:, 2:4).^2, 2));
angle = 2 * atan2(s, q(:, 1));
k = 2 * ones(size(s));
big = s > 1e-12;
k(big) = angle(big) ./ s(big);
v = q(:, 2:4) .* k;
end
