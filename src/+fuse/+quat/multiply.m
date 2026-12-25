function r = multiply(p, q)
%MULTIPLY Hamilton product of quaternions, scalar first.
%   R = fuse.quat.multiply(P, Q) for N-by-4 arrays (or one 1-by-4 row that is
%   applied to every row of the other input).
pw = p(:, 1);
px = p(:, 2);
py = p(:, 3);
pz = p(:, 4);
qw = q(:, 1);
qx = q(:, 2);
qy = q(:, 3);
qz = q(:, 4);
r = [pw .* qw - px .* qx - py .* qy - pz .* qz, ...
     pw .* qx + px .* qw + py .* qz - pz .* qy, ...
     pw .* qy - px .* qz + py .* qw + pz .* qx, ...
     pw .* qz + px .* qy - py .* qx + pz .* qw];
end
