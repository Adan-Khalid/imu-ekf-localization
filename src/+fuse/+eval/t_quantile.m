function x = t_quantile(p, df)
%T_QUANTILE Quantile of Student's t distribution in base MATLAB.
%   X = fuse.eval.t_quantile(P, DF) for 0.5 < P < 1. The two-sided tail
%   probability a = 2 (1 - P) satisfies a = I(DF / (DF + X^2); DF/2, 1/2),
%   with I the regularised incomplete beta function, so
%   X = sqrt(DF (1 / betaincinv(a, DF/2, 1/2) - 1)).
a = 2 * (1 - p);
x = sqrt(df .* (1 ./ betaincinv(a, df / 2, 0.5) - 1));
end
