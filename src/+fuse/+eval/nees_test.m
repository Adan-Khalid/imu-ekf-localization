function res = nees_test(e2, n, p)
%NEES_TEST Consistency test from NEES values of independent Monte Carlo runs.
%   RES = fuse.eval.nees_test(E2, N, P) for E2 (T-by-M: T time steps of M
%   independent runs) of an N-dimensional error, with probability P
%   (default 0.95). Two checks, both valid when time steps are correlated:
%     perStep  at each time step the average over the M runs times M is
%              chi-square with N*M degrees of freedom if the filter is
%              consistent; shareInBand is the fraction of steps whose run
%              average lies inside that two-sided band (about P expected).
%     runMean  each run's time-averaged NEES is one independent sample;
%              meanNees is their mean and [ciLow, ciHigh] its t-interval
%              over runs. The filter passes when N lies inside it.
%   RES also holds the per-step run average (stepMean) and the band.
if nargin < 3
    p = 0.95;
end
[~, m] = size(e2);
res.stepMean = mean(e2, 2);
res.band = fuse.eval.chi2_band(n, m, p);
res.shareInBand = mean(res.stepMean >= res.band(1) & res.stepMean <= res.band(2));
runAvg = mean(e2, 1, 'omitnan');
res.runAvg = runAvg(:);
res.meanNees = mean(runAvg);
if m > 1
    half = fuse.eval.t_quantile((1 + p) / 2, m - 1) * std(runAvg) / sqrt(m);
else
    half = NaN;
end
res.ciLow = res.meanNees - half;
res.ciHigh = res.meanNees + half;
res.pass = res.ciLow <= n && n <= res.ciHigh;
end
