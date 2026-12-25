function summary = e03_phone_poses(~, outRoot)
%E03_PHONE_POSES Attitude filters on phone rotations between poses of known angle.
%   SUMMARY = e03_phone_poses(MODE, OUTROOT) reads (MODE is not used: the logs
%   are short) the rotation logs of
%   config/phone.json (a box turned by 90 degrees between rest poses, and a
%   free-motion log that ends in its starting pose). Rest phases are found
%   from the gyro rate. For each method the rotation angle between
%   consecutive rest poses is compared with 90 degrees, and for the free log
%   the angle between the first and last pose with 0 degrees. Writes
%   OUTROOT/attitude/phone_poses.csv and f05_phone_poses.png; skipped with a
%   note when no log is present. Gyro only removes the bias measured in the
%   first rest phase; the filters use the noise measured by e01 when
%   available.
cfg = fuse.util.read_config('phone');
logs = {'yaw', cfg.yawLog, cfg.expectedTurnDeg; 'tilt', cfg.tiltLog, cfg.expectedTurnDeg; ...
        'free', cfg.freeLog, 0};
outDir = fullfile(outRoot, 'attitude');
noise = phone_noise(outRoot);
rows = {};
for L = 1:size(logs, 1)
    file = fullfile(cfg.folder, logs{L, 2});
    if ~isfile(file)
        continue
    end
    d = fuse.data.read_phone(file);
    segs = rest_segments(d, cfg);
    if size(segs, 1) < 2
        continue
    end
    s1 = segs(1, 1):segs(1, 2);
    if isempty(d.mag)
        q0 = fuse.quat.from_acc(mean(d.acc(s1, :), 1));
    else
        q0 = fuse.quat.from_acc_mag(mean(d.acc(s1, :), 1), mean(d.mag(s1, :), 1));
    end
    b0 = mean(d.gyr(s1, :), 1);
    methods = run_methods(d, q0, b0, noise);
    for m = 1:size(methods, 1)
        q = methods{m, 3};
        pose = zeros(size(segs, 1), 4);
        for j = 1:size(segs, 1)
            mid = round(mean(segs(j, :)));
            pose(j, :) = q(mid, :);
        end
        if strcmp(logs{L, 1}, 'free')
            pairs = [1, size(segs, 1)];
        else
            pairs = [(1:size(segs, 1) - 1)', (2:size(segs, 1))'];
        end
        for p = 1:size(pairs, 1)
            qa = pose(pairs(p, 1), :);
            rel = fuse.quat.multiply(fuse.quat.conjugate(qa), pose(pairs(p, 2), :));
            ang = fuse.quat.angle(rel) * 180 / pi;
            rows(end + 1, :) = {logs{L, 1}, p, methods{m, 1}, methods{m, 2}, ang, logs{L, 3}, ...
                                ang - logs{L, 3}}; %#ok<AGROW>
        end
    end
end
summary = [];
if isempty(rows)
    fuse.util.write_csv(table({'no rotation log found'}, 'VariableNames', {'note'}), ...
                        fullfile(outDir, 'phone_poses_skipped.csv'));
    return
end
summary = cell2table(rows, 'VariableNames', {'log', 'move', 'method', 'axes', ...
                                             'measured_deg', 'expected_deg', 'error_deg'});
fuse.util.write_csv(summary, fullfile(outDir, 'phone_poses.csv'));
f = figure('Visible', 'off', 'Position', [100, 100, 1000, 420]);
hold on;
names = unique(strcat(summary.method, '_', string(summary.axes)), 'stable');
cols = lines(numel(names));
key = strcat(summary.method, '_', string(summary.axes));
for i = 1:numel(names)
    k = key == names(i);
    plot(find(k), abs(summary.error_deg(k)), 'o', 'Color', cols(i, :), ...
         'MarkerFaceColor', cols(i, :), 'DisplayName', strrep(names(i), '_', ', ') + " axes");
end
xlabel('move (all logs, in order)');
ylabel('|angle error| at rest (deg)');
title('Phone rotations between poses of known angle');
legend('Location', 'northeastoutside');
fuse.report.save_figure(f, fullfile(outRoot, 'figures', 'f05_phone_poses.png'));
end

function noise = phone_noise(outRoot)
%PHONE_NOISE The phone's own measured noise (e01), or the assumed values.
sim = fuse.util.read_config('attitude_sim');
noise = fuse.sim.measured_noise(outRoot, sim.noise, {'phone'});
noise.measured = strcmp(noise.source, 'phone');
end

function segs = rest_segments(d, cfg)
%REST_SEGMENTS Start and end samples of rest phases longer than restMinSeconds.
w = sqrt(sum(d.gyr.^2, 2)) * 180 / pi;
w = movmean(w, max(1, round(0.5 * d.fs)));
rest = w < cfg.restGyroThresholdDps;
edges = diff([0; rest; 0]);
a = find(edges == 1);
b = find(edges == -1) - 1;
keep = (b - a) / d.fs >= cfg.restMinSeconds;
segs = [a(keep), b(keep)];
end

function methods = run_methods(d, q0, b0, noise)
%RUN_METHODS Gyro only and the three filters, without and (if logged) with the
%   magnetometer. Every method starts from Q0 with the bias B0 of the first rest.
g = 9.81;
tau = noise.Na / (g * noise.Ng);
beta = sqrt(3 / 4) * noise.Ng * sqrt(d.fs);
prm = struct('Ng', noise.Ng, 'Kb', noise.Kb, 'Na', noise.Na, 'accExtra', 0, ...
             'sigmaPsi', 5 * pi / 180, 'sigmaTheta0', 2 * pi / 180, 'sigmaB0', 0.01, 'b0', b0);
methods = {'gyro', 6, fuse.att.gyro_only(d.gyr - b0, d.fs, q0)};
axesSet = false;
if ~isempty(d.mag)
    axesSet = [false, true];
end
for useMag = axesSet
    mag = [];
    if useMag
        mag = d.mag;
    end
    ax = 6 + 3 * useMag;
    out = fuse.att.ekf(d.acc, d.gyr, mag, d.fs, prm, q0);
    qc = fuse.att.complementary(d.acc, d.gyr - b0, mag, d.fs, tau, q0);
    methods(end + 1, :) = {'complementary', ax, qc}; %#ok<AGROW>
    methods(end + 1, :) = {'madgwick', ax, ...
                           fuse.att.madgwick(d.acc, d.gyr - b0, mag, d.fs, beta, q0)}; %#ok<AGROW>
    methods(end + 1, :) = {'ekf', ax, out.q}; %#ok<AGROW>
end
end
