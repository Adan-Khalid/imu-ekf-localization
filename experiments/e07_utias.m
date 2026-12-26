function summary = e07_utias(mode, outRoot, dataRoot)
%E07_UTIAS Robot EKF on the UTIAS multi-robot recordings (real check).
%   SUMMARY = e07_utias(MODE, OUTROOT, DATAROOT) downloads the datasets of
%   config/utias.json into DATAROOT/utias (never into the repository),
%   tunes two scale factors (process noise, measurement noise) on the tuning
%   datasets by the lowest mean position RMSE, and scores each robot of the
%   test datasets once: EKF position RMSE, heading RMSE and mean NEES over
%   the three pose states, against odometry-only dead reckoning. The
%   dataset has velocity commands instead of wheel odometry and no gyro, so
%   the yaw rate comes from the commands and the bias state is not used.
%   Writes OUTROOT/robot/utias_tuning.csv, utias_test.csv and
%   utias_summary.csv (median, smallest and largest value over the test
%   runs); a note if the download fails. Figures: f11_utias_path.png (first test robot, odometry
%   alone and the EKF with 95 % ellipses against motion capture) and
%   media/utias_art.png, the EKF panel without titles for the preview.
cfg = fuse.util.read_config('utias');
outDir = fullfile(outRoot, 'robot');
folder = fullfile(dataRoot, 'utias');
sets = unique([cfg.tuningDatasets(:); cfg.testDatasets(:)])';
robots = cfg.robots(:)';
if strcmp(mode, 'quick')
    sets = sets(1);
    robots = robots(1);
end
dirs = containers.Map('KeyType', 'double', 'ValueType', 'char');
try
    for ds = sets
        dirs(ds) = fetch(cfg, ds, folder);
    end
catch err
    fuse.util.write_csv(table({err.message}, 'VariableNames', {'note'}), ...
                        fullfile(outDir, 'utias_skipped.csv'));
    summary = [];
    return
end
tuneSets = intersect(cfg.tuningDatasets(:)', sets);
testSets = intersect(cfg.testDatasets(:)', sets);
if strcmp(mode, 'quick')
    testSets = tuneSets;
end
runs = load_runs(cfg, dirs, tuneSets, robots, mode);
gr = cfg.grids;
rows = zeros(0, 4);
for a = gr.processScale(:)'
    for b = gr.measScale(:)'
        e = zeros(numel(runs), 1);
        nm = zeros(numel(runs), 1);
        for i = 1:numel(runs)
            est = fuse.robot.run_ekf(runs{i}, make_flt(cfg, a, b, runs{i}));
            err = runs{i}.truth(:, 1:3) - est.x(:, 1:3);
            err(:, 3) = fuse.util.wrap(err(:, 3));
            e(i) = sqrt(mean(sum(err(:, 1:2).^2, 2)));
            nm(i) = mean(fuse.eval.nees(err, est.P(1:3, 1:3, :)), 'omitnan');
        end
        rows(end + 1, :) = [a, b, mean(e), mean(nm)]; %#ok<AGROW>
    end
end
[~, best] = min(rows(:, 3));
tuning = array2table(rows, 'VariableNames', {'process_scale', 'meas_scale', 'mean_pos_rmse_m', ...
                                             'mean_nees_3'});
tuning.chosen = (1:size(rows, 1))' == best;
atEdge = ismember(rows(best, 1), gr.processScale([1, end])) || ...
         ismember(rows(best, 2), gr.measScale([1, end]));
tuning.choice_at_grid_edge = repmat(atEdge, size(rows, 1), 1);
fuse.util.write_csv(tuning, fullfile(outDir, 'utias_tuning.csv'));

test = load_runs(cfg, dirs, testSets, robots, mode);
out = {};
for i = 1:numel(test)
    r = test{i};
    est = fuse.robot.run_ekf(r, make_flt(cfg, rows(best, 1), rows(best, 2), r));
    err = r.truth(:, 1:3) - est.x(:, 1:3);
    err(:, 3) = fuse.util.wrap(err(:, 3));
    e2 = fuse.eval.nees(err, est.P(1:3, 1:3, :));
    odo = fuse.robot.dead_reckon(r, 'wheels');
    used = mean(est.nis(isfinite(est.nis)) <= cfg.gate);
    out(end + 1, :) = {r.dataset, r.robot, numel(r.t) * r.dt, ...
                       sqrt(mean(sum(err(:, 1:2).^2, 2))), sqrt(mean(err(:, 3).^2)) * 180 / pi, ...
                       mean(e2), sqrt(mean(sum((odo(:, 1:2) - r.truth(:, 1:2)).^2, 2))), ...
                       size(r.meas, 1), used, rows(best, 1), rows(best, 2)}; %#ok<AGROW>
end
summary = cell2table(out, 'VariableNames', {'dataset', 'robot', 'duration_s', 'ekf_pos_rmse_m', ...
    'ekf_head_rmse_deg', 'mean_nees_3', 'odometry_pos_rmse_m', 'landmark_measurements', ...
    'share_measurements_used', 'process_scale', 'meas_scale'});
fuse.util.write_csv(summary, fullfile(outDir, 'utias_test.csv'));
fuse.util.write_csv(spread(summary, {'ekf_pos_rmse_m', 'ekf_head_rmse_deg', 'mean_nees_3', ...
                                     'odometry_pos_rmse_m', 'share_measurements_used'}), ...
                    fullfile(outDir, 'utias_summary.csv'));
note = fullfile(outRoot, 'figures', 'f11_utias_path_skipped.csv');
if isfile(note)
    delete(note);
end
try
    plot_utias(outRoot, cfg, test{1}, rows(best, 1:2));
catch err
    fuse.util.write_csv(table({err.message}, 'VariableNames', {'note'}), note);
end
end

function plot_utias(outRoot, cfg, r, scales)
%PLOT_UTIAS One real robot over the first plotSeconds of its recording:
%   odometry alone and the EKF with 95 % ellipses every 5 s, against the
%   motion-capture path and the surveyed landmarks. The preview art is the
%   EKF panel turned by 90 degrees (the arena is taller than wide), framed
%   on the paths at 794 x 640 with a short legend large enough to read in a
%   thumbnail, and grabbed with print, which keeps the figure size.
c = fuse.report.style([]);
est = fuse.robot.run_ekf(r, make_flt(cfg, scales(1), scales(2), r));
odo = fuse.robot.dead_reckon(r, 'wheels');
n = min(numel(r.t), round(cfg.plotSeconds / r.dt));
same = @(xy) xy;
lim = view_limits(r, n, same);
f = figure('Visible', 'off', 'Position', [100, 100, 1000, 620]);
titles = {'Odometry only (velocity commands)', 'EKF: commands and landmark sightings'};
for p = 1:2
    subplot(1, 2, p);
    draw_path(r, n, est, odo, p == 2, c, 1, same);
    axis equal;
    axis(lim);
    xlabel('x (m)');
    ylabel('y (m)');
    title(titles{p});
    legend('Location', 'southoutside', 'Orientation', 'horizontal', 'NumColumns', 2);
end
sgtitle(sprintf('UTIAS dataset %d, robot %d, first %d s: estimate against motion capture', ...
                r.dataset, r.robot, round(n * r.dt)));
fuse.report.save_figure(f, fullfile(outRoot, 'figures', 'f11_utias_path.png'));

turn = @(xy) [xy(:, 2), -xy(:, 1)];
f = figure('Visible', 'off', 'Position', [0, 0, 794, 640]);
ax = axes(f, 'Position', [0, 0, 1, 1]);
draw_path(r, n, est, odo, true, c, 2.2, turn);
axis(ax, 'equal');
axis(ax, art_limits(r, n, est, odo, turn, 794 / 640));
set(ax, 'XTickLabel', [], 'YTickLabel', []);
fuse.report.style(f);
keys = {'motion-capture path', 'motion capture (truth)'
        'EKF estimate', 'EKF with 95 % ellipses'
        'odometry alone', 'odometry alone'};
h = gobjects(1, 3);
for k = 1:3
    h(k) = findobj(ax, 'DisplayName', keys{k, 1});
    h(k).DisplayName = keys{k, 2};
end
legend(ax, h, 'Location', 'south', 'NumColumns', 2, 'FontSize', 20);
img = print(f, '-RGBImage', '-r192');
close(f);
folder = fullfile(outRoot, 'media');
if ~isfolder(folder)
    mkdir(folder);
end
imwrite(img, fullfile(folder, 'utias_art.png'));
end

function draw_path(r, n, est, odo, withEkf, c, w, tf)
%DRAW_PATH Landmarks, the true path, odometry and (WITHEKF) the EKF path
%   with its 95 % ellipses, for the first N samples; W scales line widths
%   and TF maps N-by-2 points to plot coordinates (a rotation or identity).
hold on;
lm = tf(r.landmarks);
plot(lm(:, 1), lm(:, 2), 'k^', 'MarkerFaceColor', [0.35, 0.35, 0.35], ...
     'MarkerSize', 6 + 2 * w, 'DisplayName', 'landmarks (surveyed)');
xy = tf(r.truth(1:n, 1:2));
plot(xy(:, 1), xy(:, 2), 'Color', c.truth, 'LineWidth', 1.2 * w, ...
     'DisplayName', 'motion-capture path');
xy = tf(odo(1:n, 1:2));
plot(xy(:, 1), xy(:, 2), '--', 'Color', c.odometry, 'LineWidth', 1.2 * w, ...
     'DisplayName', 'odometry alone');
if withEkf
    step = round(5 / r.dt);
    first = true;
    for k = step:step:n
        xy = tf(fuse.report.ellipse(est.x(k, 1:2), est.P(1:2, 1:2, k), 0.95));
        h = fill(xy(:, 1), xy(:, 2), c.band, 'EdgeColor', c.ekf, 'FaceAlpha', 0.45, ...
                 'LineWidth', 0.6, 'DisplayName', '95 % ellipse (EKF)');
        if ~first
            h.HandleVisibility = 'off';
        end
        first = false;
    end
    xy = tf(est.x(1:n, 1:2));
    plot(xy(:, 1), xy(:, 2), 'Color', c.ekf, 'LineWidth', 1.5 * w, 'DisplayName', 'EKF estimate');
end
xy = tf(r.truth(1, 1:2));
plot(xy(1), xy(2), 'ko', 'MarkerFaceColor', 'w', 'MarkerSize', 5 + 2 * w, 'DisplayName', 'start');
end

function lim = view_limits(r, n, tf)
%VIEW_LIMITS Axis limits around the true path and the landmarks, in the
%   plot coordinates of TF (odometry that leaves the arena is cut off).
pts = tf([r.truth(1:n, 1:2); r.landmarks(all(isfinite(r.landmarks), 2), :)]);
lo = min(pts, [], 1) - 0.4;
hi = max(pts, [], 1) + 0.4;
lim = [lo(1), hi(1), lo(2), hi(2)];
end

function lim = art_limits(r, n, est, odo, tf, aspect)
%ART_LIMITS Limits around the true, EKF and odometry paths (not every
%   landmark), with a third more height below for the legend, at
%   width / height ASPECT in the plot coordinates of TF.
pts = tf([r.truth(1:n, 1:2); est.x(1:n, 1:2); odo(1:n, 1:2)]);
lo = min(pts, [], 1) - 0.3;
hi = max(pts, [], 1) + 0.3;
lim = fit_aspect([lo(1), hi(1), lo(2), hi(2)], aspect);
lim(3) = lim(3) - 0.35 * (lim(4) - lim(3));
lim = fit_aspect(lim, aspect);
end

function lim = fit_aspect(lim, aspect)
%FIT_ASPECT Widen the shorter side of the axis limits LIM about its centre
%   so that width / height equals ASPECT and equal scaling fills the axes.
w = lim(2) - lim(1);
h = lim(4) - lim(3);
if w / h < aspect
    pad = (aspect * h - w) / 2;
    lim(1:2) = lim(1:2) + [-pad, pad];
else
    pad = (w / aspect - h) / 2;
    lim(3:4) = lim(3:4) + [-pad, pad];
end
end

function target = fetch(cfg, ds, folder)
%FETCH Download and unpack one dataset into its own folder if needed, and
%   return the folder that holds its Barcodes.dat.
own = fullfile(folder, sprintf('dataset%d', ds));
found = dir(fullfile(own, '**', 'Barcodes.dat'));
if isempty(found)
    if ~isfolder(own)
        mkdir(own);
    end
    zipFile = fullfile(folder, sprintf('dataset%d.zip', ds));
    if ~isfile(zipFile)
        fuse.util.download(sprintf(cfg.urlTemplate, ds), zipFile);
    end
    unzip(zipFile, own);
    found = dir(fullfile(own, '**', 'Barcodes.dat'));
    if isempty(found)
        error('e07:layout', 'No Barcodes.dat in %s.', zipFile);
    end
end
target = found(1).folder;
end

function runs = load_runs(cfg, dirs, sets, robots, mode)
%LOAD_RUNS Runs of the given datasets and robots (cropped in quick mode).
runs = {};
for ds = sets
    for rb = robots
        r = fuse.data.read_utias(dirs(ds), rb, cfg.fs);
        if strcmp(mode, 'quick')
            n = min(numel(r.t), round(cfg.quickSeconds * cfg.fs));
            r = crop(r, n);
        end
        r.dataset = ds;
        r.robot = rb;
        runs{end + 1} = r; %#ok<AGROW>
    end
end
end

function r = crop(r, n)
%CROP Keep the first N samples of a run.
r.t = r.t(1:n);
r.truth = r.truth(1:n, :);
r.wheelSpeed = r.wheelSpeed(1:n);
r.wheelRate = r.wheelRate(1:n);
r.gyro = r.gyro(1:n);
r.meas = r.meas(r.meas(:, 1) <= n, :);
end

function flt = make_flt(cfg, procScale, measScale, run)
%MAKE_FLT Filter settings scaled from the base values of the config.
b = cfg.base;
flt.sigmaV = sqrt(procScale) * b.sigmaV;
flt.Ng = sqrt(procScale) * b.yawNoiseDensity;
flt.Kg = 0;
flt.sigmaR = sqrt(measScale) * b.sigmaR;
flt.sigmaPhi = sqrt(measScale) * b.sigmaPhiDeg * pi / 180;
flt.useGyro = false;
flt.gate = cfg.gate;
flt.P0 = diag([b.sigmaPos0^2, b.sigmaPos0^2, (b.sigmaTheta0Deg * pi / 180)^2, 0]);
flt.x0 = run.truth(1, :)';
end

function S = spread(T, names)
%SPREAD Median, smallest and largest value of each column over the test runs.
v = T{:, names};
S = table(names(:), median(v, 1)', min(v, [], 1)', max(v, [], 1)', ...
          repmat(height(T), numel(names), 1), ...
          'VariableNames', {'metric', 'median', 'min', 'max', 'runs'});
end
