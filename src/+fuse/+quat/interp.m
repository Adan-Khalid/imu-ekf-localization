function q = interp(tRef, qRef, t, maxGap)
%INTERP Quaternions at new times, interpolated between reference samples.
%   Q = fuse.quat.interp(TREF, QREF, T, MAXGAP) for reference times TREF
%   (increasing, N-by-1) and unit quaternions QREF (N-by-4) returns Q at the
%   times T (M-by-4): normalised linear interpolation between the two
%   neighbouring samples, after flipping the sign of the second where needed
%   so both lie in the same hemisphere. Q is NaN outside [TREF(1), TREF(end)]
%   and where the two neighbours are more than MAXGAP seconds apart (gaps in
%   the reference).
tRef = tRef(:);
t = t(:);
q = nan(numel(t), 4);
inside = t >= tRef(1) & t <= tRef(end);
if ~any(inside) || numel(tRef) < 2
    return
end
idx = interp1(tRef, (1:numel(tRef))', t(inside), 'linear');
i0 = min(floor(idx), numel(tRef) - 1);
w = idx - i0;
qa = qRef(i0, :);
qb = qRef(i0 + 1, :);
flip = sum(qa .* qb, 2) < 0;
qb(flip, :) = -qb(flip, :);
qi = fuse.quat.unit((1 - w) .* qa + w .* qb);
gap = tRef(i0 + 1) - tRef(i0) > maxGap;
qi(gap, :) = NaN;
q(inside, :) = qi;
end
