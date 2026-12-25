function out = fit_noise(tau, sigma)
%FIT_NOISE White noise, bias instability and rate random walk from an Allan curve.
%   OUT = fuse.allan.fit_noise(TAU, SIGMA) for one axis. Each term is read
%   from the part of the log-log curve whose local slope is within 0.15 of
%   its own slope (the slope method of IEEE Std 952); NaN if there is none:
%     white noise N        slope -1/2, value of the fitted line at tau = 1 s
%     rate random walk K   slope +1/2, value of the fitted line at tau = 3 s
%     bias instability B   slope 0, B = min(sigma) / sqrt(2 ln 2 / pi)
%   Units follow SIGMA: for a gyro in rad/s, N is rad/s/sqrt(Hz), B rad/s
%   and K rad/s/sqrt(s). OUT also keeps the tau used for each term. Only
%   points with at least 9 independent clusters (tau up to max(tau) / 4.5,
%   about 25 % error or less) are used, so the noisy end of the curve
%   cannot pick the slope.
keep = tau(:) <= max(tau) / 4.5;
if nnz(keep) < 3
    keep = true(size(tau(:)));
end
tau = tau(keep);
sigma = sigma(keep);
lt = log10(tau(:));
ls = log10(sigma(:));
slope = diff(ls) ./ diff(lt);
mid = (lt(1:end - 1) + lt(2:end)) / 2;
[out.N, out.tauN] = line_value(lt, ls, slope, mid, -0.5, 0);
[out.K, out.tauK] = line_value(lt, ls, slope, mid, 0.5, log10(3));
[smin, i] = min(sigma(:));
out.B = smin / sqrt(2 * log(2) / pi);
out.tauB = tau(i);
end

function [value, tauUsed] = line_value(lt, ls, slope, mid, target, at)
%LINE_VALUE Value at log10(tau) = AT of a line with slope TARGET fitted to
%   the curve where its local slope is within 0.15 of TARGET: each such
%   segment gives a value, and the median of them is used, so one noisy
%   segment cannot set the result. With no such segment the noise term is
%   not visible in the curve and the value is NaN.
near = find(abs(slope - target) <= 0.15);
if isempty(near)
    value = NaN;
    tauUsed = NaN;
    return
end
l0 = interp1(lt, ls, mid(near));
value = median(10.^(l0(:) + target * (at - mid(near(:)))));
tauUsed = 10^median(mid(near));
end
