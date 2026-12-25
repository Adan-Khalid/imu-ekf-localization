function x = chi2_quantile(p, k)
%CHI2_QUANTILE Chi-square quantile in base MATLAB.
%   X = fuse.eval.chi2_quantile(P, K) is the value below which a chi-square
%   variable with K degrees of freedom falls with probability P. A
%   chi-square variable with K degrees of freedom is a gamma variable with
%   shape K/2 and scale 2, so X = 2 * gammaincinv(P, K/2).
x = 2 * gammaincinv(p, k / 2);
end
