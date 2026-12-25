function y = percentile(x, p)
%PERCENTILE Percentile of a sample in base MATLAB, ignoring NaN.
%   Y = fuse.eval.percentile(X, P) for P in percent. The sorted values are
%   placed at 100 (i - 0.5) / n and Y is interpolated linearly between
%   them (clamped at the ends), the same rule as MATLAB's prctile.
x = sort(x(isfinite(x)));
n = numel(x);
if n == 0
    y = nan(size(p));
    return
end
if n == 1
    y = repmat(x, size(p));
    return
end
pos = 100 * ((1:n)' - 0.5) / n;
y = interp1(pos, x(:), min(max(p, pos(1)), pos(end)));
end
