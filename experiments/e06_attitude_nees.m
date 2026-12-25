function summary = e06_attitude_nees(mode, outRoot)
%E06_ATTITUDE_NEES Attitude EKF consistency on simulated motion, plus BROAD.
%   SUMMARY = e06_attitude_nees(MODE, OUTROOT) runs the attitude EKF (6 and
%   9 axes) with correctly set noise on simulated rotation runs (no linear
%   acceleration; gyro and accelerometer noise measured, from
%   fuse.sim.measured_noise, written to sim_noise.csv; the true initial
%   gyro bias drawn from the filter's prior in every run) and writes the
%   NEES test (3 degrees of freedom, fuse.eval.nees_test) to
%   OUTROOT/attitude/sim_nees.csv. If the BROAD
%   results of e02 exist, it also draws f10: the inclination NEES (2 degrees
%   of freedom) of the EKF on each BROAD test trial, design against tuned
%   settings, next to its expected value 2.
cfg = fuse.util.read_config('attitude_sim');
st = cfg.study;
nRuns = st.runsFull;
if strcmp(mode, 'quick')
    nRuns = st.runsQuick;
    cfg.duration = 20;
end
mn = fuse.sim.measured_noise(outRoot, cfg.noise);
cfg.noise.Ng = mn.Ng;
cfg.noise.Kb = mn.Kb;
cfg.noise.Na = mn.Na;
fuse.util.write_csv(struct2table(mn, 'AsArray', true), ...
                    fullfile(outRoot, 'attitude', 'sim_noise.csv'));
nz = cfg.noise;
fl = cfg.filter;
prm = struct('Ng', nz.Ng, 'Kb', nz.Kb, 'Na', nz.Na, 'accExtra', 0, ...
             'sigmaPsi', fl.sigmaPsiDeg * pi / 180, 'sigmaTheta0', fl.sigmaTheta0, ...
             'sigmaB0', fl.sigmaB0, 'g', cfg.g);
rows = {};
for useMag = [false, true]
    e2 = [];
    rm = zeros(nRuns, 1);
    for r = 1:nRuns
        s = RandStream('mt19937ar', 'Seed', st.seed0 + 50000 + r);
        run = cfg;
        run.noise.b0 = fl.sigmaB0 * randn(s, 1, 3);
        sim = fuse.sim.attitude_motion(run, st.seed0 + r);
        q0 = fuse.quat.multiply(sim.q(1, :), ...
                                fuse.quat.from_rotvec(fl.sigmaTheta0 * randn(s, 1, 3)));
        mag = [];
        if useMag
            mag = sim.mag;
        end
        out = fuse.att.ekf(sim.acc, sim.gyr, mag, sim.fs, prm, q0);
        e2(:, r) = fuse.eval.attitude_nees(out.q, out.Ptheta, sim.q, 'full'); %#ok<AGROW>
        [~, ~, tot] = fuse.eval.attitude_errors(out.q, sim.q);
        rm(r) = fuse.eval.rmse(tot) * 180 / pi;
    end
    nt = fuse.eval.nees_test(e2, 3);
    rows(end + 1, :) = {6 + 3 * useMag, nRuns, cfg.duration, nt.meanNees, nt.ciLow, ...
                        nt.ciHigh, nt.pass, nt.shareInBand, sqrt(mean(rm.^2))}; %#ok<AGROW>
end
summary = cell2table(rows, 'VariableNames', {'axes', 'runs', 'duration_s', 'mean_nees', ...
    'ci_low', 'ci_high', 'consistent', 'share_steps_in_band', 'total_rmse_deg'});
fuse.util.write_csv(summary, fullfile(outRoot, 'attitude', 'sim_nees.csv'));

file = fullfile(outRoot, 'attitude', 'broad_trials.csv');
if isfile(file)
    T = readtable(file, 'TextType', 'char');
    T = T(strcmp(T.split, 'test') & strcmp(T.method, 'ekf'), :);
    c = fuse.report.style([]);
    f = figure('Visible', 'off', 'Position', [100, 100, 1000, 440]);
    hold on;
    specs = {6, 'design', c.odometry, 'o'; 6, 'tuned', c.ekf, 'o'; ...
             9, 'design', c.odometry, 's'; 9, 'tuned', c.ekf, 's'};
    for s = 1:size(specs, 1)
        S = T(T.axes == specs{s, 1} & strcmp(T.setting, specs{s, 2}), :);
        plot(1:height(S), S.nees_incl_motion, specs{s, 4}, 'Color', specs{s, 3}, ...
             'DisplayName', sprintf('%d axes, %s', specs{s, 1}, specs{s, 2}));
    end
    yline(2, 'k--', 'expected value 2', 'HandleVisibility', 'off');
    set(gca, 'YScale', 'log');
    xlabel('BROAD test trial (index)');
    ylabel('mean inclination NEES in motion');
    title('Attitude EKF on real motion: measured-noise settings against tuned');
    legend('Location', 'northeastoutside');
    fuse.report.save_figure(f, fullfile(outRoot, 'figures', 'f10_broad_nees.png'));
end
end
