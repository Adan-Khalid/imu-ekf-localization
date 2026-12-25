function q = from_acc(acc)
%FROM_ACC Tilt-only orientation from one gravity sample (heading arbitrary).
%   Q = fuse.quat.from_acc(ACC) returns the smallest rotation that takes the
%   measured up direction to the earth z ax.
a = acc(:)' / norm(acc);
ax = cross(a, [0, 0, 1]);
s = norm(ax);
angle = atan2(s, a(3));
if s < 1e-12
    q = [1, 0, 0, 0];
    if a(3) < 0
        q = [0, 1, 0, 0];
    end
    return
end
q = fuse.quat.from_rotvec(ax / s * angle);
end
