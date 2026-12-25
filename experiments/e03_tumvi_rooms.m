function summary = e03_tumvi_rooms(mode, outRoot, dataRoot)
%E03_TUMVI_ROOMS Attitude filters set from the measured noise, in handheld motion.
%   SUMMARY = e03_tumvi_rooms(MODE, OUTROOT, DATAROOT) runs the attitude
%   filters (6 axes; the dataset has no magnetometer) on the TUM VI room
%   sequences against motion-capture truth. The IMU is the same BMI160 whose
%   noise e01 measured at rest, so this is the direct test of the question
%   whether noise measured at rest keeps the EKF consistent in motion.
%   Settings:
%     design    from e01's measured noise: complementary tau = Na / (g Ng),
%               Madgwick beta = sqrt(3/4) Ng sqrt(fs), EKF with the measured
%               Ng, Na, Kb and no extra accelerometer noise
%     inflated  EKF with TUM VI's own recipe for camera-IMU calibration
%               (white noise x2, bias random walk x10)
%     tuned     the grid value with the lowest mean inclination RMSE over
%               the tuning rooms only (config/tumvi.json); others are test
%   Every method starts from the truth at the first sample and a zero gyro
%   bias (the sequences start in motion, so there is no rest to measure it).
%   Errors (inclination, BROAD definition) and the EKF's inclination NEES
%   (2 degrees of freedom) use only samples with truth. Outputs in
%   OUTROOT/attitude: tumvi_noise_used.csv, tumvi_tuning.csv,
%   tumvi_rooms.csv, tumvi_summary.csv; figure f05_tumvi_room.png.
cfg = fuse.util.read_config('tumvi');
rm = cfg.rooms;
use = rm.sequences(:)';
tune = rm.tuning(:)';
if strcmp(mode, 'quick')
    use = rm.quick(:)';
    tune = intersect(tune, use);
end
folder = fullfile(dataRoot, 'tumvi');
rooms = cell(1, max(use));
for k = use
    d = fuse.data.read_tumvi_room(rm, folder, k);
    if strcmp(mode, 'quick')
        d = crop(d, rm.quickSeconds);
    end
    rooms{k} = d;
end
outDir = fullfile(outRoot, 'attitude');
noise = noise_sets(outRoot, cfg);
fuse.util.write_csv(struct2table(rmfield(noise, 'inflated'), 'AsArray', true), ...
                    fullfile(outDir, 'tumvi_noise_used.csv'));
g = 9.81;
fs = rooms{use(1)}.fs;
design = struct('tau', noise.Na / (g * noise.Ng), 'beta', sqrt(3 / 4) * noise.Ng * sqrt(fs), ...
                'accExtra', 0);
[tuned, tuningTable] = tune_settings(cfg, rooms(tune), noise);
fuse.util.write_csv(tuningTable, fullfile(outDir, 'tumvi_tuning.csv'));

jobs = {'gyro', 'none', NaN, noise
        'complementary', 'design', design.tau, noise
        'complementary', 'tuned', tuned.complementary, noise
        'madgwick', 'design', design.beta, noise
        'madgwick', 'tuned', tuned.madgwick, noise
        'ekf', 'design', design.accExtra, noise
        'ekf', 'inflated', design.accExtra, noise.inflated
        'ekf', 'tuned', tuned.ekf, noise};
band = [fuse.eval.chi2_quantile(0.025, 2), fuse.eval.chi2_quantile(0.975, 2)];
rows = {};
for k = use
    split = 'test';
    if ismember(k, rm.tuning)
        split = 'tuning';
    end
    d = rooms{k};
    for j = 1:size(jobs, 1)
        [q, out] = run_method(d, jobs{j, 1}, jobs{j, 3}, jobs{j, 4}, cfg);
        [~, inc] = fuse.eval.attitude_errors(q(d.valid, :), d.q(d.valid, :));
        [nm, inBand] = deal(NaN);
        if ~isempty(out)
            e2 = fuse.eval.attitude_nees(q(d.valid, :), out.Ptheta(:, :, d.valid), ...
                                         d.q(d.valid, :), 'inclination');
            nm = mean(e2);
            inBand = mean(e2 >= band(1) & e2 <= band(2));
        end
        rows(end + 1, :) = {k, split, d.t(end), mean(d.valid), jobs{j, 1}, jobs{j, 2}, ...
                            jobs{j, 3}, fuse.eval.rmse(inc) * 180 / pi, ...
                            max(inc) * 180 / pi, nm, inBand}; %#ok<AGROW>
    end
end
T = cell2table(rows, 'VariableNames', {'room', 'split', 'duration_s', 'truth_share', ...
    'method', 'setting', 'value', 'incl_rmse_deg', 'incl_max_deg', 'nees_incl_mean', ...
    'nees_share_in_band'});
fuse.util.write_csv(T, fullfile(outDir, 'tumvi_rooms.csv'));
summary = summarise(T);
fuse.util.write_csv(summary, fullfile(outDir, 'tumvi_summary.csv'));
plot_room(outRoot, rooms, use, rm, jobs, cfg, band);
end

function d = crop(d, seconds)
%CROP Keep the first SECONDS of a sequence (quick runs).
k = d.t <= seconds;
d.t = d.t(k);
d.acc = d.acc(k, :);
d.gyr = d.gyr(k, :);
d.q = d.q(k, :);
d.valid = d.valid(k);
end

function noise = noise_sets(outRoot, cfg)
%NOISE_SETS The measured noise of this IMU (e01) and TUM VI's inflated set.
%   Falls back to TUM VI's own Allan values if e01 has not produced them;
%   noise.source says which.
ref = cfg.reference;
assumed = struct('Ng', ref.gyroWhite, 'Kb', ref.gyroRandomWalk, 'Na', ref.accelWhite);
mn = fuse.sim.measured_noise(outRoot, assumed, {'tumvi'});
noise = struct('source', mn.source, 'kb_source', mn.kb_source, 'Ng', mn.Ng, 'Na', mn.Na, ...
               'Kb', mn.Kb);
if strcmp(mn.source, 'assumed')
    noise.source = 'tumvi_published';
end
if strcmp(mn.kb_source, 'assumed')
    noise.kb_source = 'tumvi_published';
end
infl = noise;
infl.Ng = ref.inflateWhite * noise.Ng;
infl.Na = ref.inflateWhite * noise.Na;
infl.Kb = ref.inflateRandomWalk * noise.Kb;
noise.inflated = infl;
end

function [q, out] = run_method(d, method, value, noise, cfg)
%RUN_METHOD One filter with one setting on one sequence, from the truth.
out = [];
switch method
    case 'gyro'
        q = fuse.att.gyro_only(d.gyr, d.fs, d.q0);
    case 'complementary'
        q = fuse.att.complementary(d.acc, d.gyr, [], d.fs, value, d.q0);
    case 'madgwick'
        q = fuse.att.madgwick(d.acc, d.gyr, [], d.fs, value, d.q0);
    case 'ekf'
        e = cfg.ekf;
        prm = struct('Ng', noise.Ng, 'Kb', noise.Kb, 'Na', noise.Na, 'accExtra', value, ...
                     'sigmaTheta0', e.sigmaTheta0Deg * pi / 180, 'sigmaB0', e.sigmaB0, ...
                     'b0', [0, 0, 0]);
        out = fuse.att.ekf(d.acc, d.gyr, [], d.fs, prm, d.q0);
        q = out.q;
end
end

function [tuned, T] = tune_settings(cfg, rooms, noise)
%TUNE_SETTINGS Grid search on the tuning rooms only (inclination RMSE).
gr = cfg.grids;
specs = {'complementary', gr.tau; 'madgwick', gr.beta; 'ekf', gr.accExtra};
rows = {};
chosen = false(0, 1);
edge = false(0, 1);
for s = 1:size(specs, 1)
    vals = specs{s, 2};
    err = zeros(numel(vals), 1);
    for v = 1:numel(vals)
        e = zeros(numel(rooms), 1);
        for i = 1:numel(rooms)
            d = rooms{i};
            q = run_method(d, specs{s, 1}, vals(v), noise, cfg);
            [~, inc] = fuse.eval.attitude_errors(q(d.valid, :), d.q(d.valid, :));
            e(i) = fuse.eval.rmse(inc);
        end
        err(v) = mean(e) * 180 / pi;
        rows(end + 1, :) = {specs{s, 1}, vals(v), err(v)}; %#ok<AGROW>
    end
    [~, b] = min(err);
    tuned.(specs{s, 1}) = vals(b);
    chosen = [chosen; (1:numel(err))' == b]; %#ok<AGROW>
    % Zero (no extra noise) is a natural lower bound, not a grid limit.
    atEdge = b == numel(err) || (b == 1 && vals(1) > 0);
    edge = [edge; repmat(atEdge, numel(err), 1)]; %#ok<AGROW>
end
T = cell2table(rows, 'VariableNames', {'method', 'value', 'mean_incl_rmse_deg'});
T.chosen = chosen;
T.choice_at_grid_edge = edge;
end

function S = summarise(T)
%SUMMARISE Test-room statistics per method and setting.
T = T(strcmp(T.split, 'test'), :);
[g, method, setting] = findgroups(T.method, T.setting);
S = table(method, setting, splitapply(@numel, T.incl_rmse_deg, g), ...
          splitapply(@mean, T.incl_rmse_deg, g), splitapply(@median, T.incl_rmse_deg, g), ...
          splitapply(@max, T.incl_rmse_deg, g), splitapply(@median, T.nees_incl_mean, g), ...
          splitapply(@median, T.nees_share_in_band, g), ...
          'VariableNames', {'method', 'setting', 'rooms', 'mean_incl_rmse_deg', ...
                            'median_incl_rmse_deg', 'worst_incl_rmse_deg', ...
                            'median_nees_incl', 'median_share_in_band'});
end

function plot_room(outRoot, rooms, use, rm, jobs, cfg, band)
%PLOT_ROOM Inclination error and EKF NEES over time on the first test room.
c = fuse.report.style([]);
test = setdiff(use, rm.tuning);
if isempty(test)
    test = use;
end
d = rooms{test(1)};
f = figure('Visible', 'off', 'Position', [100, 100, 1000, 640]);
subplot(2, 1, 1);
hold on;
show = {'gyro', 'none', c.gyro, 'gyro only'; 'complementary', 'tuned', c.comp, 'complementary'
        'madgwick', 'tuned', c.madgwick, 'Madgwick'; 'ekf', 'tuned', c.ekf, 'EKF'};
for s = 1:size(show, 1)
    j = find(strcmp(jobs(:, 1), show{s, 1}) & strcmp(jobs(:, 2), show{s, 2}), 1);
    q = run_method(d, jobs{j, 1}, jobs{j, 3}, jobs{j, 4}, cfg);
    [~, inc] = fuse.eval.attitude_errors(q, d.q);
    plot(d.t, inc * 180 / pi, 'Color', show{s, 3}, 'DisplayName', show{s, 4});
end
ylabel('inclination error (deg)');
title(sprintf('TUM VI room %d (test), 6 axes, tuned settings', test(1)));
legend('Location', 'northwest');
subplot(2, 1, 2);
hold on;
fill([d.t(1), d.t(end), d.t(end), d.t(1)], [band(1), band(1), band(2), band(2)], c.band, ...
     'EdgeColor', 'none', 'DisplayName', '95 % band, one sample');
show = {'design', c.ekf, 'EKF, measured noise'; 'inflated', c.baseline, 'EKF, inflated noise'};
for s = 1:size(show, 1)
    j = find(strcmp(jobs(:, 1), 'ekf') & strcmp(jobs(:, 2), show{s, 1}), 1);
    [q, out] = run_method(d, 'ekf', jobs{j, 3}, jobs{j, 4}, cfg);
    e2 = nan(size(d.t));
    e2(d.valid) = fuse.eval.attitude_nees(q(d.valid, :), out.Ptheta(:, :, d.valid), ...
                                          d.q(d.valid, :), 'inclination');
    plot(d.t, movmean(e2, round(d.fs), 'omitnan'), 'Color', show{s, 2}, ...
         'DisplayName', [show{s, 3}, ' (1 s mean)']);
end
yline(2, ':', 'expected 2', 'HandleVisibility', 'off');
set(gca, 'YScale', 'log');
xlabel('time (s)');
ylabel('inclination NEES');
legend('Location', 'northwest');
fuse.report.save_figure(f, fullfile(outRoot, 'figures', 'f05_tumvi_room.png'));
end
