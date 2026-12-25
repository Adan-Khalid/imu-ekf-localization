function xy = ellipse(mu, P, p, nPts)
%ELLIPSE Points on the uncertainty ellipse of a 2-D Gaussian.
%   XY = fuse.report.ellipse(MU, P, PROB, NPTS) returns NPTS-by-2 points on
%   the ellipse that holds probability PROB (default 0.95) of a Gaussian
%   with mean MU (1-by-2) and covariance P (2-by-2). The radius scale is
%   sqrt of the chi-square quantile with 2 degrees of freedom,
%   sqrt(-2 ln(1 - PROB)).
if nargin < 3
    p = 0.95;
end
if nargin < 4
    nPts = 60;
end
a = linspace(0, 2 * pi, nPts)';
[V, D] = eig((P + P') / 2);
k = sqrt(-2 * log(1 - p));
xy = mu(:)' + k * [cos(a), sin(a)] * sqrt(max(D, 0)) * V';
end
