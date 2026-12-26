function summary = e01_allan_tumvi(mode, outRoot, dataRoot)
%E01_ALLAN_TUMVI Allan deviation: known-truth check, then a real IMU at rest.
%   SUMMARY = e01_allan_tumvi(MODE, OUTROOT, DATAROOT) first runs the noise
%   reading on simulated rate data with known white noise N and rate random
%   walk K (several seeds) and writes true against recovered values to
%   OUTROOT/allan/sim_recovery.csv, with the largest error of each case in
%   sim_recovery_summary.csv. It then reads the start of the TUM VI
%   static recording (BMI160, config/tumvi.json; quick mode 15 min, full
%   mode 12 h, both after a 10 min warm-up), computes the overlapping Allan
%   deviation of each axis, reads N, bias instability B and K (NaN where the
%   curve shows no segment of the expected slope) and writes:
%     tumvi_noise.csv      per sensor and axis
%     tumvi_adev.csv       the curves
%     tumvi_reference.csv  median over axes against TUM VI's own values from
%                          the full 111 h (an implementation check)
%     f01_allan_tumvi.png  curves with the fitted -1/2 and +1/2 lines
%   and the design table recomputed with the measured values.
outDir = fullfile(outRoot, 'allan');
known_truth(mode, outDir);

cfg = fuse.util.read_config('tumvi');
seconds = cfg.static.hoursFull * 3600;
if strcmp(mode, 'quick')
    seconds = cfg.static.minutesQuick * 60;
end
d = fuse.data.read_tumvi_static(cfg.static, fullfile(dataRoot, 'tumvi'), seconds);
sensors = {'gyro', d.gyr, 'rad/s'; 'accel', d.acc, 'm/s^2'};
axn = 'XYZ';
rows = {};
curves = [];
fits = cell(2, 3);
for s = 1:2
    [sig, tau, err] = fuse.allan.adev(sensors{s, 2}, d.fs);
    for ax = 1:3
        fit = fuse.allan.fit_noise(tau, sig(:, ax));
        fits{s, ax} = fit;
        rows(end + 1, :) = {sensors{s, 1}, axn(ax), sensors{s, 3}, fit.N, fit.B, fit.K, ...
                            fit.tauB, d.hours, d.fs, d.jitter, ...
                            min(d.temp), max(d.temp)}; %#ok<AGROW>
        curves = [curves; repmat(s, numel(tau), 1), repmat(ax, numel(tau), 1), tau, ...
                  sig(:, ax), err(:, ax)]; %#ok<AGROW>
    end
end
summary = cell2table(rows, 'VariableNames', {'sensor', 'axis', 'unit', 'white_density', ...
    'bias_instability', 'rate_random_walk', 'tau_bias_s', 'log_hours', 'fs_hz', ...
    'dt_jitter_s', 'temp_min_c', 'temp_max_c'});
fuse.util.write_csv(summary, fullfile(outDir, 'tumvi_noise.csv'));
C = array2table(curves, 'VariableNames', {'sensor', 'axis', 'tau_s', 'adev', 'err'});
fuse.util.write_csv(C, fullfile(outDir, 'tumvi_adev.csv'));
fuse.util.write_csv(reference_table(summary, cfg.reference, d), ...
                    fullfile(outDir, 'tumvi_reference.csv'));
plot_allan(outRoot, curves, fits, cfg.reference, d.hours);

g = summary(strcmp(summary.sensor, 'gyro'), :);
a = summary(strcmp(summary.sensor, 'accel'), :);
ngMed = median(g.white_density, 'omitnan');
measured = struct('gyro_noise_density_dps_per_rthz', ngMed * 180 / pi, ...
                  'gyro_bias_instability_dph', median(g.bias_instability) * 180 / pi * 3600, ...
                  'accel_noise_density_ug_per_rthz', ...
                  median(a.white_density, 'omitnan') / 9.81 * 1e6, ...
                  'imu_fs_hz', d.fs);
design_calculations(measured, fullfile(outRoot, 'design', 'design_table_measured.csv'));
end

function T = reference_table(S, ref, d)
%REFERENCE_TABLE Median over axes against TUM VI's values from all 111 h.
g = strcmp(S.sensor, 'gyro');
a = strcmp(S.sensor, 'accel');
q = {'gyro_white_density', 'rad/s/sqrt(Hz)', median(S.white_density(g), 'omitnan'), ref.gyroWhite
     'gyro_rate_random_walk', 'rad/s/sqrt(s)', median(S.rate_random_walk(g), 'omitnan'), ...
     ref.gyroRandomWalk
     'accel_white_density', 'm/s^2/sqrt(Hz)', median(S.white_density(a), 'omitnan'), ref.accelWhite
     'accel_random_walk', 'm/s^2/sqrt(s)', median(S.rate_random_walk(a), 'omitnan'), ...
     ref.accelRandomWalk};
T = cell2table(q, 'VariableNames', {'quantity', 'unit', 'this_repo', 'tumvi_full_111h'});
T.ratio = T.this_repo ./ T.tumvi_full_111h;
T.hours_used = repmat(d.hours, height(T), 1);
T.byte_range = repmat({d.byteRange}, height(T), 1);
end

function known_truth(mode, outDir)
%KNOWN_TRUTH Recover known N and K from simulated rate data.
fs = 100;
hours = 2;
seeds = 1:5;
if strcmp(mode, 'quick')
    hours = 0.25;
    seeds = 1:2;
end
cases = [1e-3, 0; 1e-3, 1e-5; 2e-4, 2e-5];
rows = zeros(0, 7);
for c = 1:size(cases, 1)
    for sd = seeds
        x = fuse.sim.white_noise(round(hours * 3600 * fs), fs, cases(c, 1), cases(c, 2), sd);
        [sig, tau] = fuse.allan.adev(x, fs);
        fit = fuse.allan.fit_noise(tau, sig);
        rows(end + 1, :) = [c, sd, cases(c, 1), fit.N, cases(c, 2), fit.K, hours]; %#ok<AGROW>
    end
end
T = array2table(rows, 'VariableNames', {'case', 'seed', 'true_N', 'recovered_N', ...
                                        'true_K', 'recovered_K', 'hours'});
T.N_rel_error = T.recovered_N ./ T.true_N - 1;
T.K_rel_error = T.recovered_K ./ T.true_K - 1;
T.K_rel_error(T.true_K == 0) = NaN;
fuse.util.write_csv(T, fullfile(outDir, 'sim_recovery.csv'));
g = findgroups(T.case);
worst = @(x) max(abs(x));
found = @(x) sum(isfinite(x));
S = table(unique(T.case), splitapply(worst, T.N_rel_error, g), ...
          splitapply(worst, T.K_rel_error, g), splitapply(found, T.recovered_K, g), ...
          splitapply(@numel, T.seed, g), 'VariableNames', {'case', 'max_abs_N_rel_error', ...
          'max_abs_K_rel_error', 'runs_K_found', 'runs'});
fuse.util.write_csv(S, fullfile(outDir, 'sim_recovery_summary.csv'));
end

function plot_allan(outRoot, curves, fits, ref, hours)
%PLOT_ALLAN Allan deviation of each axis with the fitted slope lines.
c = fuse.report.style([]);
f = figure('Visible', 'off', 'Position', [100, 100, 1100, 460]);
labels = {'gyro (rad/s)', 'accelerometer (m/s^2)'};
refN = [ref.gyroWhite, ref.accelWhite];
refK = [ref.gyroRandomWalk, ref.accelRandomWalk];
cols = {c.madgwick, c.comp, c.ekf};
axn = 'XYZ';
for s = 1:2
    subplot(1, 2, s);
    hold on;
    for ax = 1:3
        k = curves(:, 1) == s & curves(:, 2) == ax;
        tau = curves(k, 3);
        errorbar(tau, curves(k, 4), curves(k, 5), 'Color', cols{ax}, ...
                 'DisplayName', ['axis ', axn(ax)]);
        fit = fits{s, ax};
        if isfinite(fit.N)
            plot(tau, fit.N ./ sqrt(tau), ':', 'Color', cols{ax}, 'HandleVisibility', 'off');
        end
        if isfinite(fit.K)
            plot(tau, fit.K * sqrt(tau / 3), '--', 'Color', cols{ax}, 'HandleVisibility', 'off');
        end
    end
    tau = unique(curves(curves(:, 1) == s, 3));
    plot(tau, refN(s) ./ sqrt(tau), '-', 'Color', c.baseline, 'LineWidth', 0.8, ...
         'DisplayName', 'TUM VI values (111 h)');
    plot(tau, refK(s) * sqrt(tau / 3), '-', 'Color', c.baseline, 'LineWidth', 0.8, ...
         'HandleVisibility', 'off');
    set(gca, 'XScale', 'log', 'YScale', 'log');
    xlabel('averaging time \tau (s)');
    ylabel(['Allan deviation, ', labels{s}]);
    title('dotted: slope -1/2 (N), dashed: slope +1/2 (K)', 'FontWeight', 'normal');
    legend('Location', 'southwest');
end
sgtitle(sprintf('BMI160 at rest (TUM VI, %.1f h): Allan deviation with the fitted noise lines', ...
                hours));
fuse.report.save_figure(f, fullfile(outRoot, 'figures', 'f01_allan_tumvi.png'));
end
