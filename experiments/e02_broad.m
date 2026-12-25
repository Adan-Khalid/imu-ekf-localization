function summary = e02_broad(mode, outRoot, dataRoot)
%E02_BROAD Attitude filters on the BROAD benchmark against optical truth.
%   SUMMARY = e02_broad(MODE, OUTROOT, DATAROOT) downloads the BROAD trials
%   (config/broad.json) into DATAROOT/broad if they are missing, then:
%   0. Reproduces the benchmark's published Madgwick result (all trials,
%      beta 0.12, its own initial state and C code variant) as a check of
%      the implementation, and runs the same setting with the field
%      reference of the 2010 report.
%   1. Noise of the BROAD IMU from the longest rest phase of each tuning
%      trial (Allan deviation, white noise read at slope -1/2).
%   2. Design settings from that noise: complementary tau = Na / (g Ng),
%      Madgwick beta = sqrt(3/4) Ng sqrt(fs), EKF with the measured noise
%      only (accExtra = 0).
%   3. Tuned settings: the grid value with the lowest mean error over the
%      tuning trials only (inclination for 6 axes, total for 9 axes).
%   4. Every method and setting on every trial, errors with the BROAD
%      definitions during motion, EKF NEES (inclination, and full for 9
%      axes), two EKF ablations (no bias state; accelerometer gate).
%   Every method starts from the same orientation (accelerometer and
%   magnetometer averaged over the rest at the start of the trial) and the
%   same gyro bias (mean gyro over that rest).
%   Outputs in OUTROOT/attitude: broad_reproduction.csv, broad_noise.csv,
%   broad_tuning.csv, broad_trials.csv, broad_summary.csv, broad_groups.csv,
%   broad_paired.csv; figures f03 and f04.
cfg = fuse.util.read_config('broad');
names = cfg.trials;
tune = cfg.tuningTrials(:)';
if strcmp(mode, 'quick')
    use = cfg.quickTrials(:)';
    tune = intersect(tune, use);
else
    use = 1:numel(names);
end
folder = fullfile(dataRoot, 'broad');
fetch(cfg, names(use), folder);
outDir = fullfile(outRoot, 'attitude');
trials = cell(1, numel(names));
for i = use
    d = fuse.data.read_broad(fullfile(folder, [names{i}, '.mat']));
    if strcmp(mode, 'quick')
        d = crop(d, cfg.quickSeconds);
    end
    trials{i} = prepare(d, cfg);
end

fuse.util.write_csv(reproduce(trials(use), cfg, mode), fullfile(outDir, 'broad_reproduction.csv'));

noise = imu_noise(trials(tune));
fuse.util.write_csv(struct2table(noise), fullfile(outDir, 'broad_noise.csv'));
g = 9.81;
design.tau = noise.Na / (g * noise.Ng);
design.beta = sqrt(3 / 4) * noise.Ng * sqrt(noise.fs);
design.accExtra = 0;

[tuned, tuningTable] = tune_settings(cfg, trials(tune), noise);
fuse.util.write_csv(tuningTable, fullfile(outDir, 'broad_tuning.csv'));

testIdx = setdiff(use, cfg.tuningTrials);
assert(isempty(intersect(testIdx, cfg.tuningTrials)), 'Tuning and test trials overlap.');
rows = {};
for i = use
    split = 'test';
    if ismember(i, cfg.tuningTrials)
        split = 'tuning';
    end
    [grp, sub] = trial_group(names{i});
    r = score_all(trials{i}, cfg, noise, design, tuned);
    for j = 1:numel(r)
        rows(end + 1, :) = [{names{i}, split, grp, sub, trials{i}.restSeconds}, r{j}]; %#ok<AGROW>
    end
end
T = cell2table(rows, 'VariableNames', {'trial', 'split', 'group', 'subgroup', 'init_rest_s', ...
    'method', 'axes', 'setting', 'value', 'incl_rmse_deg', 'head_rmse_deg', 'total_rmse_deg', ...
    'nees_incl_motion', 'nees_incl_rest', 'nees_full_motion'});
fuse.util.write_csv(T, fullfile(outDir, 'broad_trials.csv'));
[summary, groups] = summarise(T);
fuse.util.write_csv(summary, fullfile(outDir, 'broad_summary.csv'));
fuse.util.write_csv(groups, fullfile(outDir, 'broad_groups.csv'));
fuse.util.write_csv(paired(T, cfg), fullfile(outDir, 'broad_paired.csv'));
plot_trials(outRoot, T, trials, use, names, cfg, noise, tuned);
end

function fetch(cfg, names, folder)
%FETCH Download missing trial files (curl, outside MATLAB's libraries).
if ~isfolder(folder)
    mkdir(folder);
end
for i = 1:numel(names)
    file = fullfile(folder, [names{i}, '.mat']);
    if isfile(file)
        continue
    end
    url = sprintf(cfg.urlTemplate, cfg.commit, names{i});
    fuse.util.download(url, file);
end
end

function d = crop(d, seconds)
%CROP Keep the first SECONDS of a trial (quick runs).
n = min(size(d.acc, 1), round(seconds * d.fs));
d.acc = d.acc(1:n, :);
d.gyr = d.gyr(1:n, :);
d.mag = d.mag(1:n, :);
d.q = d.q(1:n, :);
d.movement = d.movement(1:n);
end

function d = prepare(d, cfg)
%PREPARE Initial orientation and gyro bias from the rest at the start.
%   The rest is the samples before the first motion sample, at most
%   initMaxSeconds. If it is shorter than initSeconds, the first initSeconds
%   are used for the orientation and the bias is set to zero.
first = find(d.movement, 1);
if isempty(first)
    first = numel(d.movement) + 1;
end
nRest = min(first - 1, round(cfg.initMaxSeconds * d.fs));
nMin = max(1, round(cfg.initSeconds * d.fs));
if nRest >= nMin
    k = 1:nRest;
    d.b0 = mean(d.gyr(k, :), 1);
else
    k = 1:nMin;
    d.b0 = [0, 0, 0];
end
d.restSeconds = nRest / d.fs;
d.q0 = fuse.quat.from_acc_mag(mean(d.acc(k, :), 1), mean(d.mag(k, :), 1));
end

function [grp, sub] = trial_group(name)
%TRIAL_GROUP Group and subgroup of a BROAD trial from its name.
grp = 'undisturbed';
keys = {'rotation', 'translation', 'combined'};
if contains(name, '_disturbed_')
    grp = 'disturbed';
    keys = {'tapping', 'vibration', 'stationary_magnet', 'attached_magnet', 'office', 'mixed'};
end
sub = 'other';
for k = 1:numel(keys)
    if contains(name, keys{k})
        sub = keys{k};
        return
    end
end
end

function T = reproduce(trials, cfg, mode)
%REPRODUCE The benchmark's published Madgwick result with its own setup.
%   Same as the benchmark's example code: 9 axes, beta from the published
%   file, initial state from the first sample (its quatFromAccMag), raw
%   gyro, mean over trials of the per-trial RMSE during motion. Variant
%   'original_code' uses the C code's field reference; 'paper' uses the
%   report's.
pub = cfg.published;
rz = [cos(pi / 4), 0, 0, sin(pi / 4)];
variants = {'original_code', 'paper'};
rows = {};
for v = 1:numel(variants)
    e = zeros(numel(trials), 3);
    for i = 1:numel(trials)
        d = trials{i};
        q0 = fuse.quat.multiply(rz, broad_initial(d.acc(1, :), d.mag(1, :)));
        q = fuse.att.madgwick(d.acc, d.gyr, d.mag, d.fs, pub.beta, q0, variants{v});
        [h, inc, tot] = fuse.eval.attitude_errors(q, d.q);
        m = d.movement;
        e(i, :) = [fuse.eval.rmse(tot(m)), fuse.eval.rmse(h(m)), fuse.eval.rmse(inc(m))] * 180 / pi;
    end
    mu = mean(e, 1);
    rows(end + 1, :) = {variants{v}, mode, numel(trials), pub.beta, mu(1), mu(2), mu(3), ...
                        pub.totalRmseDeg, pub.headingRmseDeg, pub.inclinationRmseDeg, ...
                        mu(1) - pub.totalRmseDeg}; %#ok<AGROW>
end
T = cell2table(rows, 'VariableNames', {'variant', 'mode', 'trials', 'beta', 'total_rmse_deg', ...
    'heading_rmse_deg', 'incl_rmse_deg', 'published_total_deg', 'published_heading_deg', ...
    'published_incl_deg', 'total_minus_published_deg'});
end

function q = broad_initial(acc, mag)
%BROAD_INITIAL Initial state as in the benchmark's quatFromAccMag (its frame).
z = acc(:);
x = cross(cross(z, -mag(:)), z);
y = cross(z, x);
R = [x / norm(x), y / norm(y), z / norm(z)];
w = sqrt(max(0, (1 + R(1, 1) + R(2, 2) + R(3, 3)) / 4));
a = copysign(sqrt(max(0, (1 + R(1, 1) - R(2, 2) - R(3, 3)) / 4)), R(3, 2) - R(2, 3));
b = copysign(sqrt(max(0, (1 - R(1, 1) + R(2, 2) - R(3, 3)) / 4)), R(1, 3) - R(3, 1));
c = copysign(sqrt(max(0, (1 - R(1, 1) - R(2, 2) + R(3, 3)) / 4)), R(2, 1) - R(1, 2));
q = [w, a, b, c];
end

function v = copysign(v, s)
%COPYSIGN Magnitude of V with the sign of S (positive for S = 0).
if s < 0
    v = -v;
end
end

function noise = imu_noise(trials)
%IMU_NOISE White-noise densities of gyro and accelerometer from rest phases.
ng = [];
na = [];
for i = 1:numel(trials)
    d = trials{i};
    seg = longest_rest(d.movement);
    if numel(seg) < 5 * d.fs
        continue
    end
    for ax = 1:3
        [s, tau] = fuse.allan.adev(d.gyr(seg, ax), d.fs);
        fit = fuse.allan.fit_noise(tau, s);
        ng(end + 1) = fit.N; %#ok<AGROW>
        [s, tau] = fuse.allan.adev(d.acc(seg, ax), d.fs);
        fit = fuse.allan.fit_noise(tau, s);
        na(end + 1) = fit.N; %#ok<AGROW>
    end
end
if all(isnan(ng)) || all(isnan(na))
    error('e02:rest', 'No rest phase of at least 5 s with a readable white-noise level.');
end
noise.Ng = median(ng, 'omitnan');
noise.Na = median(na, 'omitnan');
noise.restSegments = numel(ng) / 3;
noise.fs = trials{1}.fs;
end

function seg = longest_rest(movement)
%LONGEST_REST Sample indices of the longest run of rest samples.
rest = ~movement(:);
edges = diff([0; rest; 0]);
starts = find(edges == 1);
stops = find(edges == -1) - 1;
if isempty(starts)
    seg = [];
    return
end
[~, j] = max(stops - starts);
seg = (starts(j):stops(j))';
end

function [tuned, T] = tune_settings(cfg, trials, noise)
%TUNE_SETTINGS Grid search on the tuning trials only.
gr = cfg.grids;
specs = {'complementary', gr.tau; 'madgwick', gr.beta; 'ekf', gr.accExtra};
rows = {};
chosen = false(0, 1);
edge = false(0, 1);
for s = 1:size(specs, 1)
    for useMag = [false, true]
        err = zeros(numel(specs{s, 2}), 1);
        for v = 1:numel(specs{s, 2})
            e = zeros(numel(trials), 1);
            for i = 1:numel(trials)
                q = run_method(trials{i}, specs{s, 1}, useMag, specs{s, 2}(v), 'tuned', cfg, noise);
                [~, inc, tot] = fuse.eval.attitude_errors(q, trials{i}.q);
                m = trials{i}.movement;
                if useMag
                    e(i) = fuse.eval.rmse(tot(m));
                else
                    e(i) = fuse.eval.rmse(inc(m));
                end
            end
            err(v) = mean(e) * 180 / pi;
            rows(end + 1, :) = {specs{s, 1}, 6 + 3 * useMag, specs{s, 2}(v), err(v)}; %#ok<AGROW>
        end
        [~, b] = min(err);
        tuned.(sprintf('%s%d', specs{s, 1}, 6 + 3 * useMag)) = specs{s, 2}(b);
        chosen = [chosen; (1:numel(err))' == b]; %#ok<AGROW>
        % Zero (no extra noise) is a natural lower bound, not a grid limit.
        atEdge = b == numel(err) || (b == 1 && specs{s, 2}(1) > 0);
        edge = [edge; repmat(atEdge, numel(err), 1)]; %#ok<AGROW>
    end
end
T = cell2table(rows, 'VariableNames', {'method', 'axes', 'value', 'mean_rmse_deg'});
T.chosen = chosen;
T.choice_at_grid_edge = edge;
end

function [q, out] = run_method(d, method, useMag, value, setting, cfg, noise)
%RUN_METHOD One filter with one setting on one trial, from d.q0 and d.b0.
mag = [];
if useMag
    mag = d.mag;
end
out = [];
gyr = d.gyr - d.b0;
switch method
    case 'gyro'
        q = fuse.att.gyro_only(gyr, d.fs, d.q0);
    case 'complementary'
        q = fuse.att.complementary(d.acc, gyr, mag, d.fs, value, d.q0);
    case 'madgwick'
        variant = 'paper';
        if strcmp(setting, 'predict_first')
            variant = 'predict_first';
        end
        q = fuse.att.madgwick(d.acc, gyr, mag, d.fs, value, d.q0, variant);
    case 'ekf'
        e = cfg.ekf;
        prm = struct('Ng', noise.Ng, 'Kb', e.Kb, 'Na', noise.Na, 'accExtra', value, ...
                     'sigmaPsi', e.sigmaPsiDeg * pi / 180, ...
                     'sigmaTheta0', e.sigmaTheta0Deg * pi / 180, 'sigmaB0', e.sigmaB0, ...
                     'b0', d.b0);
        switch setting
            case 'no_bias_state'
                prm.Kb = 0;
                prm.sigmaB0 = 0;
            case 'acc_gate'
                prm.gate = e.accGate;
        end
        out = fuse.att.ekf(d.acc, d.gyr, mag, d.fs, prm, d.q0);
        q = out.q;
end
end

function r = score_all(d, cfg, noise, design, tuned)
%SCORE_ALL Every method and setting on one trial.
m = d.movement;
jobs = {'gyro', false, 'none', NaN};
for useMag = [false, true]
    ax = 6 + 3 * useMag;
    tc = tuned.(sprintf('complementary%d', ax));
    tm = tuned.(sprintf('madgwick%d', ax));
    te = tuned.(sprintf('ekf%d', ax));
    jobs = [jobs; {'complementary', useMag, 'design', design.tau; ...
                   'complementary', useMag, 'tuned', tc; ...
                   'madgwick', useMag, 'design', design.beta; ...
                   'madgwick', useMag, 'tuned', tm; ...
                   'madgwick', useMag, 'predict_first', tm; ...
                   'ekf', useMag, 'design', design.accExtra; ...
                   'ekf', useMag, 'tuned', te; ...
                   'ekf', useMag, 'no_bias_state', te; ...
                   'ekf', useMag, 'acc_gate', te}]; %#ok<AGROW>
end
r = cell(size(jobs, 1), 1);
ok = all(isfinite(d.q), 2);
for j = 1:size(jobs, 1)
    [q, out] = run_method(d, jobs{j, 1}, jobs{j, 2}, jobs{j, 4}, jobs{j, 3}, cfg, noise);
    [h, inc, tot] = fuse.eval.attitude_errors(q, d.q);
    nm = NaN;
    nr = NaN;
    nf = NaN;
    if ~isempty(out)
        e2 = nan(size(m));
        e2(ok) = fuse.eval.attitude_nees(q(ok, :), out.Ptheta(:, :, ok), d.q(ok, :), 'inclination');
        nm = mean(e2(m), 'omitnan');
        nr = mean(e2(~m), 'omitnan');
        if jobs{j, 2}
            e3 = nan(size(m));
            e3(ok) = fuse.eval.attitude_nees(q(ok, :), out.Ptheta(:, :, ok), d.q(ok, :), 'full');
            nf = mean(e3(m), 'omitnan');
        end
    end
    headRmse = NaN;
    if jobs{j, 2}
        headRmse = fuse.eval.rmse(h(m)) * 180 / pi;
    end
    r{j} = {jobs{j, 1}, 6 + 3 * jobs{j, 2}, jobs{j, 3}, jobs{j, 4}, ...
            fuse.eval.rmse(inc(m)) * 180 / pi, headRmse, fuse.eval.rmse(tot(m)) * 180 / pi, ...
            nm, nr, nf};
end
end

function [S, G] = summarise(T)
%SUMMARISE Test-trial statistics per method and setting, and per subgroup.
%   The headline error is inclination RMSE for 6 axes and total RMSE for 9.
T = T(strcmp(T.split, 'test'), :);
T.headline = T.incl_rmse_deg;
T.headline(T.axes == 9) = T.total_rmse_deg(T.axes == 9);
[g, method, ax, setting] = findgroups(T.method, T.axes, T.setting);
q25 = @(x) fuse.eval.percentile(x, 25);
q75 = @(x) fuse.eval.percentile(x, 75);
S = table(method, ax, setting, splitapply(@numel, T.headline, g), ...
          splitapply(@mean, T.headline, g), splitapply(@median, T.headline, g), ...
          splitapply(q25, T.headline, g), splitapply(q75, T.headline, g), ...
          splitapply(@mean, T.incl_rmse_deg, g), splitapply(@mean, T.head_rmse_deg, g), ...
          splitapply(@median, T.nees_incl_motion, g), ...
          splitapply(@median, T.nees_full_motion, g), ...
          'VariableNames', {'method', 'axes', 'setting', 'trials', 'mean_headline_deg', ...
                            'median_headline_deg', 'q25_headline_deg', 'q75_headline_deg', ...
                            'mean_incl_rmse_deg', 'mean_head_rmse_deg', ...
                            'median_nees_incl_motion', 'median_nees_full_motion'});
[g, grp, sub, method, ax, setting] = findgroups(T.group, T.subgroup, T.method, T.axes, T.setting);
G = table(grp, sub, method, ax, setting, splitapply(@numel, T.headline, g), ...
          splitapply(@median, T.headline, g), splitapply(@median, T.nees_incl_motion, g), ...
          'VariableNames', {'group', 'subgroup', 'method', 'axes', 'setting', 'trials', ...
                            'median_headline_deg', 'median_nees_incl_motion'});
end

function P = paired(T, cfg)
%PAIRED Per-trial differences between tuned methods on the test trials.
%   For each pair, the median of (first - second) headline error over the
%   test trials with a percentile bootstrap 95 % interval, and the share of
%   trials where the first is lower.
T = T(strcmp(T.split, 'test'), :);
pairs = {'ekf', 'madgwick'; 'ekf', 'complementary'; 'madgwick', 'complementary'; ...
         'ekf', 'gyro'};
bs = cfg.bootstrap;
s = RandStream('mt19937ar', 'Seed', bs.seed);
rows = {};
for ax = [6, 9]
    for p = 1:size(pairs, 1)
        a = pick(T, pairs{p, 1}, ax);
        b = pick(T, pairs{p, 2}, ax);
        [tr, ia, ib] = intersect(a.trial, b.trial);
        if isempty(tr)
            continue
        end
        dlt = a.err(ia) - b.err(ib);
        n = numel(dlt);
        boot = zeros(bs.resamples, 1);
        for k = 1:bs.resamples
            boot(k) = median(dlt(randi(s, n, n, 1)));
        end
        rows(end + 1, :) = {pairs{p, 1}, pairs{p, 2}, ax, n, median(dlt), ...
                            fuse.eval.percentile(boot, 2.5), fuse.eval.percentile(boot, 97.5), ...
                            mean(dlt < 0)}; %#ok<AGROW>
    end
end
P = cell2table(rows, 'VariableNames', {'first', 'second', 'axes', 'trials', ...
                                       'median_diff_deg', 'ci_low_deg', 'ci_high_deg', ...
                                       'share_first_lower'});
end

function out = pick(T, method, ax)
%PICK Headline error per trial of one method (tuned setting; gyro has none).
setting = 'tuned';
if strcmp(method, 'gyro')
    setting = 'none';
    sel = strcmp(T.method, 'gyro');
else
    sel = strcmp(T.method, method) & T.axes == ax & strcmp(T.setting, setting);
end
out.trial = T.trial(sel);
if ax == 9
    out.err = T.total_rmse_deg(sel);
else
    out.err = T.incl_rmse_deg(sel);
end
end

function plot_trials(outRoot, T, trials, use, names, cfg, noise, tuned)
%PLOT_TRIALS Inclination error over time on one test trial, and RMSE per trial.
c = fuse.report.style([]);
test = setdiff(use, cfg.tuningTrials);
shown = test(1);
want = find(strcmp(names, '21_undisturbed_fast_combined'));
if ismember(want, test)
    shown = want;
end
d = trials{shown};
t = (0:size(d.acc, 1) - 1)' / d.fs;
f = figure('Visible', 'off', 'Position', [100, 100, 1000, 420]);
hold on;
specs = {'gyro', NaN, c.gyro, 'gyro only'; ...
         'complementary', tuned.complementary6, c.comp, 'complementary'; ...
         'madgwick', tuned.madgwick6, c.madgwick, 'Madgwick'; ...
         'ekf', tuned.ekf6, c.ekf, 'EKF'};
for s = 1:size(specs, 1)
    q = run_method(d, specs{s, 1}, false, specs{s, 2}, 'tuned', cfg, noise);
    [~, inc] = fuse.eval.attitude_errors(q, d.q);
    plot(t, inc * 180 / pi, 'Color', specs{s, 3}, 'LineWidth', 1.0, 'DisplayName', specs{s, 4});
end
xlabel('time (s)');
ylabel('inclination error (deg)');
title(sprintf('BROAD trial %s (test), 6 axes, tuned settings', strrep(names{shown}, '_', ' ')));
legend('Location', 'northwest');
fuse.report.save_figure(f, fullfile(outRoot, 'figures', 'f03_broad_trial.png'));

S = T(strcmp(T.split, 'test') & T.axes == 6 & ...
      (strcmp(T.setting, 'tuned') | strcmp(T.method, 'gyro')), :);
tr = unique(S.trial, 'stable');
meths = {'gyro', 'complementary', 'madgwick', 'ekf'};
cols = {c.gyro, c.comp, c.madgwick, c.ekf};
f = figure('Visible', 'off', 'Position', [100, 100, 1100, 460]);
hold on;
for k = 1:numel(meths)
    y = nan(numel(tr), 1);
    for i = 1:numel(tr)
        sel = strcmp(S.trial, tr{i}) & strcmp(S.method, meths{k});
        if any(sel)
            y(i) = S.incl_rmse_deg(find(sel, 1));
        end
    end
    plot(1:numel(tr), y, 'o', 'Color', cols{k}, 'MarkerFaceColor', cols{k}, ...
         'DisplayName', sprintf('%s (median %.2f deg)', meths{k}, median(y, 'omitnan')));
end
set(gca, 'YScale', 'log', 'XTick', 1:numel(tr), 'XTickLabel', extractBefore(tr, 3));
xlabel('BROAD test trial');
ylabel('inclination RMSE (deg)');
title('Inclination error per test trial (6 axes, tuned settings)');
legend('Location', 'northeastoutside');
fuse.report.save_figure(f, fullfile(outRoot, 'figures', 'f04_broad_rmse.png'));
end
