function summary = e05_consistency(mode, outRoot)
%E05_CONSISTENCY Monte Carlo consistency of the robot EKF (NEES test).
%   SUMMARY = e05_consistency(MODE, OUTROOT) runs the robot EKF on simulated
%   runs of the test seeds in five cases:
%     correct        process and measurement noise set to the true values
%     process_low    process noise variances 4 times too small
%     process_high   process noise variances 4 times too large
%     meas_low       measurement noise variances 4 times too small
%     mismatch       noise set correctly, but the truth has wheel and gyro
%                    scale errors and wheel slip that the filter does not
%                    model (config realisticMismatch)
%   and a grid over separate process and measurement variance scales. The
%   pass test (fuse.eval.nees_test): the mean over runs of each run's
%   time-averaged NEES has a 95 % t-interval that contains 4, and the share
%   of time steps whose run-averaged NEES lies in its chi-square band is
%   reported next to its expected 0.95. Each run is one independent sample,
%   so the test stays valid although time steps are correlated. The gyro
%   noise (white and bias walk) is the measured one, from
%   fuse.sim.measured_noise; where it came from is written to sim_noise.csv.
%   Outputs in OUTROOT/robot: consistency_cases.csv, nees_time.csv,
%   nees_grid.csv, error_bound.csv, sim_noise.csv; figures f07, f08, f09.
cfg = fuse.util.read_config('robot_sim');
st = cfg.study;
mn = fuse.sim.measured_noise(outRoot, struct('Ng', cfg.noise.Ng, 'Kb', cfg.noise.Kg, 'Na', NaN));
cfg.noise.Ng = mn.Ng;
cfg.noise.Kg = mn.Kb;

if strcmp(mode, 'quick')
    cfg.duration = st.durationQuick;
    nRuns = st.runsQuick;
    nGrid = st.sweepRunsQuick;
else
    nRuns = st.runsFull;
    nGrid = st.sweepRunsFull;
end
seeds = st.seedsTest(1) + (0:nRuns - 1);
cases = {'correct', 1, 1, false; 'process_low', 0.25, 1, false; ...
         'process_high', 4, 1, false; 'meas_low', 1, 0.25, false; 'mismatch', 1, 1, true};
outDir = fullfile(outRoot, 'robot');
fuse.util.write_csv(struct2table(mn, 'AsArray', true), fullfile(outDir, 'sim_noise.csv'));
every = st.storeEvery;
rows = {};
stepMeans = [];
for c = 1:size(cases, 1)
    res = run_case(cfg, seeds, cases{c, 2}, cases{c, 3}, cases{c, 4}, every, true);
    nt = fuse.eval.nees_test(res.nees, 4);
    rows(end + 1, :) = {cases{c, 1}, cases{c, 2}, cases{c, 3}, numel(seeds), cfg.duration, ...
                        res.posRmse, res.headRmse, res.odoPosRmse, res.gyroPosRmse, ...
                        nt.meanNees, nt.ciLow, nt.ciHigh, nt.pass, nt.shareInBand, ...
                        mean(res.inside95)}; %#ok<AGROW>
    stepMeans = [stepMeans, nt.stepMean]; %#ok<AGROW>
    if c == 1
        tStore = res.t;
        band = nt.band;
        errBound = table(res.t, res.posErrRms, res.sigmaPos, res.headErrRms, res.sigmaHead, ...
                         'VariableNames', {'t_s', 'pos_err_rms_m', 'pos_sigma_rms_m', ...
                                           'head_err_rms_deg', 'head_sigma_rms_deg'});
        fuse.util.write_csv(errBound, fullfile(outDir, 'error_bound.csv'));
    end
end
summary = cell2table(rows, 'VariableNames', {'case', 'process_scale', 'meas_scale', 'runs', ...
    'duration_s', 'ekf_pos_rmse_m', 'ekf_head_rmse_deg', 'odometry_pos_rmse_m', ...
    'odo_gyro_pos_rmse_m', 'mean_nees', 'ci_low', 'ci_high', 'consistent', ...
    'share_steps_in_band', 'share_pos_in_95_ellipse'});
fuse.util.write_csv(summary, fullfile(outDir, 'consistency_cases.csv'));
names = [{'t_s'}, strcat('nees_', cases(:, 1)'), {'band_low', 'band_high'}];
T = array2table([tStore, stepMeans, repmat(band, numel(tStore), 1)], 'VariableNames', names);
fuse.util.write_csv(T, fullfile(outDir, 'nees_time.csv'));

scales = st.gridScales(:)';
gridSeeds = st.seedsTest(1) + (0:nGrid - 1);
gr = zeros(0, 7);
for a = scales
    for b = scales
        res = run_case(cfg, gridSeeds, a, b, false, every, false);
        nt = fuse.eval.nees_test(res.nees, 4);
        gr(end + 1, :) = [a, b, numel(gridSeeds), nt.meanNees, nt.ciLow, nt.ciHigh, ...
                          res.posRmse]; %#ok<AGROW>
    end
end
grid = array2table(gr, 'VariableNames', {'process_scale', 'meas_scale', 'runs', 'mean_nees', ...
                                         'ci_low', 'ci_high', 'ekf_pos_rmse_m'});
fuse.util.write_csv(grid, fullfile(outDir, 'nees_grid.csv'));
plot_results(outRoot, T, errBound, grid, cases(:, 1));
end

function res = run_case(cfg, seeds, qScale, rScale, mismatch, every, baselines)
%RUN_CASE All runs of one case: errors, NEES and (optionally) baselines.
if mismatch
    cfg.mismatch = cfg.realisticMismatch;
end
nR = numel(seeds);
neesAll = [];
pe2 = [];
he2 = [];
sp2 = [];
sh2 = [];
in95 = zeros(nR, 1);
odo = nan(nR, 1);
gyr = nan(nR, 1);
lim = fuse.eval.chi2_quantile(0.95, 2);
for r = 1:nR
    run = fuse.sim.robot_run(cfg, seeds(r));
    flt = fuse.robot.make_filter(cfg, qScale, rScale, run.truth(1, :)', seeds(r) + 100000);
    est = fuse.robot.run_ekf(run, flt);
    err = run.truth - est.x;
    err(:, 3) = fuse.util.wrap(err(:, 3));
    e2 = fuse.eval.nees(err, est.P);
    idx = 1:every:numel(run.t);
    neesAll(:, r) = e2(idx); %#ok<AGROW>
    pe2(:, r) = sum(err(idx, 1:2).^2, 2); %#ok<AGROW>
    he2(:, r) = err(idx, 3).^2; %#ok<AGROW>
    sp2(:, r) = squeeze(est.P(1, 1, idx) + est.P(2, 2, idx)); %#ok<AGROW>
    sh2(:, r) = squeeze(est.P(3, 3, idx)); %#ok<AGROW>
    ep2 = fuse.eval.nees(err(idx, 1:2), est.P(1:2, 1:2, idx));
    in95(r) = mean(ep2 <= lim);
    if baselines
        d1 = fuse.robot.dead_reckon(run, 'wheels');
        d2 = fuse.robot.dead_reckon(run, 'gyro');
        odo(r) = sqrt(mean(sum((d1(:, 1:2) - run.truth(:, 1:2)).^2, 2)));
        gyr(r) = sqrt(mean(sum((d2(:, 1:2) - run.truth(:, 1:2)).^2, 2)));
    end
end
res.t = run.t(idx);
res.nees = neesAll;
res.posRmse = sqrt(mean(pe2(:)));
res.headRmse = sqrt(mean(he2(:))) * 180 / pi;
res.posErrRms = sqrt(mean(pe2, 2));
res.sigmaPos = sqrt(mean(sp2, 2));
res.headErrRms = sqrt(mean(he2, 2)) * 180 / pi;
res.sigmaHead = sqrt(mean(sh2, 2)) * 180 / pi;
res.inside95 = in95;
res.odoPosRmse = sqrt(mean(odo.^2));
res.gyroPosRmse = sqrt(mean(gyr.^2));
end

function plot_results(outRoot, T, errBound, grid, names)
%PLOT_RESULTS NEES over time, error against the filter's own size, NEES grid.
c = fuse.report.style([]);
figDir = fullfile(outRoot, 'figures');
f = figure('Visible', 'off', 'Position', [100, 100, 900, 420]);
hold on;
fill([T.t_s; flipud(T.t_s)], [T.band_low; flipud(T.band_high)], c.band, ...
     'EdgeColor', 'none', 'DisplayName', '95 % band (correct filter)');
cols = {c.ekf, c.madgwick, c.comp, c.gyro, c.odometry};
for i = 1:numel(names)
    plot(T.t_s, T.(['nees_', names{i}]), 'Color', cols{i}, 'LineWidth', 1.2, ...
         'DisplayName', strrep(names{i}, '_', ' '));
end
set(gca, 'YScale', 'log');
xlabel('time (s)');
ylabel('NEES averaged over runs (4 states)');
title('Robot EKF consistency over time');
legend('Location', 'northeastoutside');
fuse.report.save_figure(f, fullfile(figDir, 'f08_nees_cases.png'));

f = figure('Visible', 'off', 'Position', [100, 100, 900, 420]);
hold on;
plot(errBound.t_s, errBound.pos_err_rms_m, 'Color', c.ekf, 'LineWidth', 1.2, ...
     'DisplayName', 'RMS position error over runs');
plot(errBound.t_s, errBound.pos_sigma_rms_m, '--', 'Color', c.truth, 'LineWidth', 1.0, ...
     'DisplayName', 'filter''s own value, sqrt(mean trace P_{xy})');
xlabel('time (s)');
ylabel('position (m)');
title('Real position error against the filter''s own estimate of it (correct noise)');
legend('Location', 'northeast');
fuse.report.save_figure(f, fullfile(figDir, 'f07_error_bound.png'));

scales = unique(grid.process_scale);
M = nan(numel(scales));
for i = 1:height(grid)
    M(scales == grid.meas_scale(i), scales == grid.process_scale(i)) = grid.mean_nees(i);
end
f = figure('Visible', 'off', 'Position', [100, 100, 640, 520]);
imagesc(log2(scales), log2(scales), log10(M));
set(gca, 'YDir', 'normal', 'XTick', log2(scales), 'YTick', log2(scales), ...
    'XTickLabel', string(scales), 'YTickLabel', string(scales));
colormap(parula);
cb = colorbar;
cb.Label.String = 'log_{10} mean NEES (consistent: log_{10} 4 = 0.60)';
for i = 1:numel(scales)
    for j = 1:numel(scales)
        text(log2(scales(j)), log2(scales(i)), sprintf('%.3g', M(i, j)), ...
             'HorizontalAlignment', 'center', 'FontSize', 9);
    end
end
xlabel('process noise variance in the filter / true');
ylabel('measurement noise variance in the filter / true');
title('Mean NEES when the noise is set wrongly');
fuse.report.save_figure(f, fullfile(figDir, 'f09_nees_grid.png'));
end
