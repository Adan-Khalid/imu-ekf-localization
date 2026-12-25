function band = chi2_band(n, runs, p)
%CHI2_BAND Two-sided band of the average NEES of a consistent filter.
%   BAND = fuse.eval.chi2_band(N, RUNS, P) for an N-dimensional error
%   averaged over RUNS independent runs. If the filter is consistent, RUNS
%   times the average is chi-square with N * RUNS degrees of freedom, so the
%   average lies in BAND = [lo, hi] with probability P (default 0.95).
if nargin < 3
    p = 0.95;
end
dof = n * runs;
band = [fuse.eval.chi2_quantile((1 - p) / 2, dof), ...
        fuse.eval.chi2_quantile((1 + p) / 2, dof)] / runs;
end
