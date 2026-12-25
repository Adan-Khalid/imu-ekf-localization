function run = read_utias(folder, robot, fs)
%READ_UTIAS One robot of a UTIAS multi-robot dataset as a run for run_ekf.
%   RUN = fuse.data.read_utias(FOLDER, ROBOT, FS) reads the plain-text files
%   of one dataset (Barcodes.dat, Landmark_Groundtruth.dat and
%   Robot<ROBOT>_Groundtruth/_Odometry/_Measurement.dat) and puts them on
%   one time base of FS Hz (default 50) from the first odometry command:
%     wheelSpeed, wheelRate  forward and angular velocity commands, held
%                            between commands (the dataset has no measured
%                            wheel odometry and no gyro; gyro = wheelRate)
%     truth                  motion capture pose, interpolated, plus a zero
%                            bias column
%     meas                   rows [sample, subject, r, phi] for landmarks only
%                            (subjects 6 to 20); sightings of other robots
%                            are dropped
%     landmarks              20-by-2, row = subject number, NaN for robots
%   Measurement files name the target by barcode; Barcodes.dat maps it to
%   the subject number. If the values already are subject numbers (1 to 20)
%   they are used as they are.
if nargin < 3
    fs = 50;
end
dt = 1 / fs;
bar = read_dat(fullfile(folder, 'Barcodes.dat'));
lmg = read_dat(fullfile(folder, 'Landmark_Groundtruth.dat'));
gt = read_dat(fullfile(folder, sprintf('Robot%d_Groundtruth.dat', robot)));
od = read_dat(fullfile(folder, sprintf('Robot%d_Odometry.dat', robot)));
ms = read_dat(fullfile(folder, sprintf('Robot%d_Measurement.dat', robot)));

t0 = max(od(1, 1), gt(1, 1));
t1 = min(od(end, 1), gt(end, 1));
t = (t0:dt:t1)';
n = numel(t);
[~, io] = unique(od(:, 1));
od = od(io, :);
run.wheelSpeed = interp1(od(:, 1), od(:, 2), t, 'previous', 'extrap');
run.wheelRate = interp1(od(:, 1), od(:, 3), t, 'previous', 'extrap');
run.gyro = run.wheelRate;
[~, ig] = unique(gt(:, 1));
gt = gt(ig, :);
th = interp1(gt(:, 1), unwrap(gt(:, 4)), t, 'linear', 'extrap');
run.truth = [interp1(gt(:, 1), gt(:, 2:3), t, 'linear', 'extrap'), ...
             fuse.util.wrap(th), zeros(n, 1)];

lms = nan(20, 2);
lms(lmg(:, 1), :) = lmg(:, 2:3);
subj = ms(:, 2);
if any(subj > 20)
    map = containers.Map(num2cell(bar(:, 2)), num2cell(bar(:, 1)));
    known = isKey(map, num2cell(subj));
    subj(known) = cell2mat(values(map, num2cell(subj(known))));
    subj(~known) = NaN;
end
keep = subj >= 6 & subj <= 20 & ms(:, 1) >= t0 & ms(:, 1) <= t1;
k = min(round((ms(keep, 1) - t0) / dt) + 1, n);
meas = [k, subj(keep), ms(keep, 3), ms(keep, 4)];
run.meas = sortrows(meas, 1);
run.landmarks = lms;
run.t = t - t0;
run.dt = dt;
run.x0 = run.truth(1, :)';
end

function m = read_dat(file)
%READ_DAT Numeric columns of a dataset text file (lines starting with # skipped).
m = readmatrix(file, 'FileType', 'text', 'CommentStyle', '#');
m = m(all(isfinite(m), 2), :);
end
