function d = read_tumvi_room(cfg, folder, k)
%READ_TUMVI_ROOM IMU and motion-capture truth of one TUM VI room sequence.
%   D = fuse.data.read_tumvi_room(CFG, FOLDER, K) for room K (1 to 6). The
%   sequence is a tar of about 1.6 GB, almost all camera images; the IMU
%   log and the truth sit in its last megabytes (dso/imu.txt,
%   dso/gt_imu.csv, dso/cam0/times.txt). Only the last CFG.tailBytes are
%   downloaded, those three files are taken out and kept in FOLDER, and the
%   tail is deleted.
%   dso/imu.txt holds the IMU samples (about 200 Hz) plus one interpolated
%   sample at each camera time; those are removed here, using the camera
%   times. The truth (pose of the IMU in the motion-capture frame, z up,
%   about 120 Hz, with gaps) is interpolated to the IMU times and is NaN in
%   gaps longer than CFG.maxTruthGapSeconds. The sequence is cut to start
%   at the first IMU sample with truth.
%   D has name, t (s), acc (m/s^2), gyr (rad/s), fs (Hz), q (truth,
%   sensor to earth, N-by-4), valid (N-by-1, truth available) and q0.
name = sprintf(cfg.nameTemplate, k);
dir1 = fullfile(folder, name);
files = fullfile(dir1, {'imu.txt', 'gt_imu.csv', 'times.txt'});
if ~all(cellfun(@isfile, files))
    extract(sprintf(cfg.urlTemplate, k), dir1, files, cfg.tailBytes);
end
imu = textscan_file(files{1}, '%u64 %f %f %f %f %f %f', ' ');
gt = textscan_file(files{2}, '%u64 %f %f %f %f %f %f %f', ',');
cam = textscan_file(files{3}, '%u64 %f %f', ' ');
isImu = ~ismember(imu{1}, cam{1});
ts = int64(imu{1}(isImu));
t0 = ts(1);
t = double(ts - t0) * 1e-9;
gyr = [imu{2}(isImu), imu{3}(isImu), imu{4}(isImu)];
acc = [imu{5}(isImu), imu{6}(isImu), imu{7}(isImu)];
[tg, iu] = unique(double(int64(gt{1}) - t0) * 1e-9);
qg = [gt{5}(iu), gt{6}(iu), gt{7}(iu), gt{8}(iu)];
q = fuse.quat.interp(tg, qg, t, cfg.maxTruthGapSeconds);
valid = all(isfinite(q), 2);
first = find(valid, 1);
if isempty(first)
    error('fuse:data:tumvi', 'No truth inside the IMU time span of %s.', name);
end
k1 = first:numel(t);
d.name = name;
d.t = t(k1) - t(first);
d.acc = acc(k1, :);
d.gyr = gyr(k1, :);
d.q = q(k1, :);
d.valid = valid(k1);
d.fs = (numel(d.t) - 1) / d.t(end);
d.q0 = d.q(1, :);
if abs(d.fs / 200 - 1) > 0.05
    error('fuse:data:tumvi', 'IMU rate of %s is %.1f Hz, expected about 200 Hz.', name, d.fs);
end
end

function extract(url, dir1, files, tailBytes)
%EXTRACT Download the tail of the tar and keep the three text files.
if ~isfolder(dir1)
    mkdir(dir1);
end
tail = [dir1, '_tail.bin'];
want = {'dso/imu.txt', 'dso/gt_imu.csv', 'dso/cam0/times.txt'};
for attempt = 1:2
    fuse.util.download(url, tail, sprintf('-%d', tailBytes));
    fid = fopen(tail, 'r');
    bytes = fread(fid, Inf, '*uint8');
    fclose(fid);
    delete(tail);
    m = fuse.data.tar_members(bytes);
    found = cellfun(@(w) find(endsWith({m.name}, w), 1), want, 'UniformOutput', false);
    if all(~cellfun(@isempty, found))
        for i = 1:numel(want)
            j = found{i};
            fid = fopen(files{i}, 'w');
            fwrite(fid, bytes(m(j).offset:m(j).offset + m(j).size - 1));
            fclose(fid);
        end
        return
    end
    tailBytes = 4 * tailBytes;
end
error('fuse:data:tumvi', 'IMU or truth file not found in the last bytes of %s.', url);
end

function c = textscan_file(file, fmt, delim)
%TEXTSCAN_FILE Columns of a text file with '#' comment lines.
fid = fopen(file, 'r');
cleanup = onCleanup(@() fclose(fid));
c = textscan(fid, fmt, 'Delimiter', delim, 'CommentStyle', '#', ...
             'MultipleDelimsAsOne', strcmp(delim, ' '));
end
