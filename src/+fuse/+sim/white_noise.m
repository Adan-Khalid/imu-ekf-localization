function x = white_noise(n, fs, density, kRw, seed)
%WHITE_NOISE Simulated rate sensor at rest: white noise plus rate random walk.
%   X = fuse.sim.white_noise(N, FS, DENSITY, KRW, SEED) returns N samples at
%   FS Hz of white noise with the given density (unit/sqrt(Hz), per-sample
%   standard deviation DENSITY * sqrt(FS)) plus a random walk of density KRW
%   (unit/sqrt(s)). Used to check the Allan deviation against theory:
%   white noise gives DENSITY / sqrt(tau), the random walk KRW sqrt(tau / 3).
s = RandStream('mt19937ar', 'Seed', seed);
x = density * sqrt(fs) * randn(s, n, 1);
if kRw > 0
    x = x + cumsum(kRw * sqrt(1 / fs) * randn(s, n, 1));
end
end
