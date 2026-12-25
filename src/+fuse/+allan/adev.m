function [sigma, tau, err] = adev(x, fs, m)
%ADEV Overlapping Allan deviation of rate samples.
%   [SIGMA, TAU, ERR] = fuse.allan.adev(X, FS, M) for samples X (N-by-C, one
%   sensor axis per column) taken at FS Hz and cluster sizes M (samples).
%   With theta the integral of X,
%       sigma^2(tau) = sum (theta(k+2m) - 2 theta(k+m) + theta(k))^2
%                      / (2 tau^2 L),   tau = m / fs,
%   with L the number of terms in the sum (N + 1 - 2m, theta starts at 0).
%   ERR is the one-sigma error from the number of independent clusters,
%   sigma / sqrt(2 (floor(N/m) - 1)). M defaults to fuse.allan.tau_grid.
n = size(x, 1);
if nargin < 3 || isempty(m)
    m = fuse.allan.tau_grid(n);
end
m = m(:);
m = m(m >= 1 & m <= floor((n - 1) / 2));
theta = [zeros(1, size(x, 2)); cumsum(x, 1)] / fs;
tau = m / fs;
sigma = zeros(numel(m), size(x, 2));
for i = 1:numel(m)
    k = m(i);
    d = theta(1 + 2 * k:end, :) - 2 * theta(1 + k:end - k, :) + theta(1:end - 2 * k, :);
    sigma(i, :) = sqrt(sum(d.^2, 1) / (2 * tau(i)^2 * size(d, 1)));
end
clusters = floor(n ./ m);
err = sigma ./ sqrt(2 * max(clusters - 1, 1));
end
