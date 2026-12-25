function summary = e04_robot_demo(mode, outRoot)
%E04_ROBOT_DEMO One simulated robot run: truth, two baselines and the EKF.
%   SUMMARY = e04_robot_demo(MODE, OUTROOT) simulates the first test seed
%   with the realistic mismatch of the config (wheel and gyro scale errors
%   and wheel slip that the filter does not model). The gyro noise of the
%   simulation and the filter is the measured one (fuse.sim.measured_noise:
%   the Allan values of the TUM VI BMI160, else BROAD, else the config). It
%   runs odometry-only and odometry-plus-gyro dead reckoning and the EKF,
%   and writes OUTROOT/robot/demo_run.csv (every 0.1 s: truth, the three
%   estimates and the EKF position covariance),
%   demo_summary.csv and the hero figure f06_hero_path.png: odometry alone
%   drifting away, the EKF on the true path with its 95 % ellipses.
cfg = fuse.util.read_config('robot_sim');
if strcmp(mode, 'quick')
    cfg.duration = cfg.study.durationQuick;
end
mn = fuse.sim.measured_noise(outRoot, struct('Ng', cfg.noise.Ng, 'Kb', cfg.noise.Kg, 'Na', NaN));
cfg.noise.Ng = mn.Ng;
cfg.noise.Kg = mn.Kb;

seed = cfg.study.seedsTest(1);
cfg.mismatch = cfg.realisticMismatch;
run = fuse.sim.robot_run(cfg, seed);
flt = fuse.robot.make_filter(cfg, 1, 1, run.truth(1, :)', seed + 100000);
est = fuse.robot.run_ekf(run, flt);
odo = fuse.robot.dead_reckon(run, 'wheels');
gyr = fuse.robot.dead_reckon(run, 'gyro');
idx = (1:10:numel(run.t))';
T = table(run.t(idx), run.truth(idx, 1), run.truth(idx, 2), odo(idx, 1), odo(idx, 2), ...
          gyr(idx, 1), gyr(idx, 2), est.x(idx, 1), est.x(idx, 2), ...
          squeeze(est.P(1, 1, idx)), squeeze(est.P(2, 2, idx)), squeeze(est.P(1, 2, idx)), ...
          'VariableNames', {'t_s', 'true_x', 'true_y', 'odo_x', 'odo_y', 'gyro_x', 'gyro_y', ...
                            'ekf_x', 'ekf_y', 'P_xx', 'P_yy', 'P_xy'});
outDir = fullfile(outRoot, 'robot');
fuse.util.write_csv(T, fullfile(outDir, 'demo_run.csv'));
pe = @(xy) sqrt(mean(sum((xy - run.truth(:, 1:2)).^2, 2)));
fe = @(xy) norm(xy(end, :) - run.truth(end, 1:2));
summary = table({'odometry only'; 'odometry + gyro'; 'EKF with landmarks'}, ...
                [pe(odo(:, 1:2)); pe(gyr(:, 1:2)); pe(est.x(:, 1:2))], ...
                [fe(odo(:, 1:2)); fe(gyr(:, 1:2)); fe(est.x(:, 1:2))], ...
                repmat(seed, 3, 1), repmat(cfg.duration, 3, 1), repmat({mn.source}, 3, 1), ...
                'VariableNames', {'method', 'pos_rmse_m', 'final_pos_err_m', 'seed', ...
                                  'duration_s', 'gyro_noise_source'});
fuse.util.write_csv(summary, fullfile(outDir, 'demo_summary.csv'));
plot_hero(outRoot, run, odo, est);
end

function plot_hero(outRoot, run, odo, est)
%PLOT_HERO Odometry alone against the EKF with uncertainty ellipses.
c = fuse.report.style([]);
f = figure('Visible', 'off', 'Position', [100, 100, 1200, 560]);
titles = {'Odometry only', 'EKF: odometry, gyro and landmarks'};
for p = 1:2
    subplot(1, 2, p);
    hold on;
    plot(run.landmarks(:, 1), run.landmarks(:, 2), 'k^', 'MarkerFaceColor', [0.3, 0.3, 0.3], ...
         'MarkerSize', 8, 'DisplayName', 'landmarks');
    plot(run.truth(:, 1), run.truth(:, 2), 'Color', c.truth, 'LineWidth', 1.0, ...
         'DisplayName', 'true path');
    if p == 1
        plot(odo(:, 1), odo(:, 2), 'Color', c.odometry, 'LineWidth', 1.4, ...
             'DisplayName', 'odometry estimate');
    else
        plot(est.x(:, 1), est.x(:, 2), 'Color', c.ekf, 'LineWidth', 1.4, ...
             'DisplayName', 'EKF estimate');
        step = round(5 / run.dt);
        for k = step:step:numel(run.t)
            xy = fuse.report.ellipse(est.x(k, 1:2), est.P(1:2, 1:2, k), 0.95);
            plot(xy(:, 1), xy(:, 2), 'Color', c.ekf, 'LineWidth', 0.8, ...
                 'HandleVisibility', 'off');
        end
    end
    axis equal;
    xlabel('x (m)');
    ylabel('y (m)');
    title(titles{p});
    legend('Location', 'southoutside', 'Orientation', 'horizontal');
end
fuse.report.save_figure(f, fullfile(outRoot, 'figures', 'f06_hero_path.png'));
end
