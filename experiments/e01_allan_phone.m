function summary = e01_allan_phone(mode, outRoot)
%E01_ALLAN_PHONE Allan deviation: known-truth check, then the phone IMU at rest.
%   SUMMARY = e01_allan_phone(MODE, OUTROOT) first runs the noise reading
%   on simulated rate data with known white noise N and rate random walk K
%   (several seeds) and writes true against recovered values to
%   OUTROOT/allan/sim_recovery.csv. It then reads the static phone log of
%   config/phone.json, computes the overlapping Allan deviation of each axis
%   on each sensor's own time stamps, reads N, bias instability B and K
%   (NaN where the curve shows no segment of the expected slope), and
%   writes phone_noise.csv, phone_adev.csv, the figure f01_allan_phone.png
%   (with the fitted -1/2 and +1/2 lines) and the design table recomputed
%   with the measured values. Without the log, SUMMARY is empty and a note
%   is written. Quick mode uses shorter simulated data and the first 10 min
%   of the log.
outDir = fullfile(outRoot, 'allan');
known_truth(mode, outDir);

cfg = fuse.util.read_config('phone');
file = fullfile(cfg.folder, cfg.staticLog);
summary = [];
if ~isfile(file)
    note = table({sprintf('no static log at %s', file)}, 'VariableNames', {'note'});
    fuse.util.write_csv(note, fullfile(outDir, 'phone_noise_skipped.csv'));
    return
end
d = fuse.data.read_phone(file);
sensors = {'gyro', d.raw.gyr, 'rad/s'; 'accel', d.raw.acc, 'm/s^2'};
axn = 'XYZ';
rows = {};
curves = [];
fits = cell(2, 3);
for s = 1:2
    raw = sensors{s, 2};
    n = size(raw.x, 1);
    if strcmp(mode, 'quick')
        n = min(n, round(600 * raw.fs));
    end
    [sig, tau, err] = fuse.allan.adev(raw.x(1:n, :), raw.fs);
    for ax = 1:3
        fit = fuse.allan.fit_noise(tau, sig(:, ax));
        fits{s, ax} = fit;
        rows(end + 1, :) = {sensors{s, 1}, axn(ax), sensors{s, 3}, fit.N, fit.B, fit.K, ...
                            fit.tauB, n / raw.fs / 3600, raw.fs, raw.jitter}; %#ok<AGROW>
        curves = [curves; repmat(s, numel(tau), 1), repmat(ax, numel(tau), 1), tau, ...
                  sig(:, ax), err(:, ax)]; %#ok<AGROW>
    end
end
summary = cell2table(rows, 'VariableNames', {'sensor', 'axis', 'unit', 'white_density', ...
    'bias_instability', 'rate_random_walk', 'tau_bias_s', 'log_hours', 'fs_hz', 'dt_jitter_s'});
fuse.util.write_csv(summary, fullfile(outDir, 'phone_noise.csv'));
C = array2table(curves, 'VariableNames', {'sensor', 'axis', 'tau_s', 'adev', 'err'});
fuse.util.write_csv(C, fullfile(outDir, 'phone_adev.csv'));
plot_phone(outRoot, curves, fits);

g = summary(strcmp(summary.sensor, 'gyro'), :);
a = summary(strcmp(summary.sensor, 'accel'), :);
ngMed = median(g.white_density, 'omitnan');
measured = struct('gyro_noise_density_dps_per_rthz', ngMed * 180 / pi, ...
                  'gyro_bias_instability_dph', median(g.bias_instability) * 180 / pi * 3600, ...
                  'accel_noise_density_ug_per_rthz', ...
                  median(a.white_density, 'omitnan') / 9.81 * 1e6, ...
                  'imu_fs_hz', g.fs_hz(1));
design_calculations(measured, fullfile(outRoot, 'design', 'design_table_measured.csv'));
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
end

function plot_phone(outRoot, curves, fits)
%PLOT_PHONE Allan deviation of each axis with the fitted slope lines.
c = fuse.report.style([]);
f = figure('Visible', 'off', 'Position', [100, 100, 1100, 460]);
labels = {'gyro (rad/s)', 'accelerometer (m/s^2)'};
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
    xline(1, ':', '\tau = 1 s', 'HandleVisibility', 'off');
    xline(3, ':', '\tau = 3 s', 'HandleVisibility', 'off');
    set(gca, 'XScale', 'log', 'YScale', 'log');
    xlabel('averaging time \tau (s)');
    ylabel(['Allan deviation, ', labels{s}]);
    title('dotted: slope -1/2 (N), dashed: slope +1/2 (K)', 'FontWeight', 'normal');
    legend('Location', 'southwest');
end
sgtitle('Phone IMU at rest: Allan deviation with the fitted noise lines');
fuse.report.save_figure(f, fullfile(outRoot, 'figures', 'f01_allan_phone.png'));
end
