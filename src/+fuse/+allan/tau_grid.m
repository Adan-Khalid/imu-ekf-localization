function m = tau_grid(n, perDecade)
%TAU_GRID Log-spaced cluster sizes for an Allan deviation of N samples.
%   M = fuse.allan.tau_grid(N, PERDECADE) returns unique integer cluster
%   sizes from 1 to floor((N - 1) / 2), PERDECADE per decade (default 10).
if nargin < 2
    perDecade = 10;
end
top = floor((n - 1) / 2);
count = max(2, ceil(log10(top) * perDecade));
m = unique(round(logspace(0, log10(top), count)))';
end
