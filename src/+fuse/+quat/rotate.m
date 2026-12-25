function w = rotate(q, v)
%ROTATE Rotate vectors from the sensor frame to the earth frame.
%   W = fuse.quat.rotate(Q, V) computes R(Q) * V row by row for N-by-4 Q and
%   N-by-3 V (either may be a single row).
u = q(:, 2:4);
t = 2 * cross_rows(u, v);
w = v + q(:, 1) .* t + cross_rows(u, t);
end

function c = cross_rows(a, b)
%CROSS_ROWS Row-wise cross product with implicit expansion.
c = [a(:, 2) .* b(:, 3) - a(:, 3) .* b(:, 2), ...
     a(:, 3) .* b(:, 1) - a(:, 1) .* b(:, 3), ...
     a(:, 1) .* b(:, 2) - a(:, 2) .* b(:, 1)];
end
