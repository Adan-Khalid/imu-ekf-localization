function d = read_tumvi_static(cfg, folder, seconds)
%READ_TUMVI_STATIC The start of the TUM VI static IMU recording (BMI160 at rest).
%   D = fuse.data.read_tumvi_static(CFG, FOLDER, SECONDS) reads the first
%   CFG.warmupSeconds + SECONDS of dataset-calib-imu-static2.npy (CFG.url,
%   111 h, 4.8 GB in all) by downloading only the bytes needed: the .npy
%   header first, then one byte range of whole rows. Each row is
%   [t (s), gyro x y z (rad/s), accel x y z (m/s^2), temperature (deg C)],
%   little-endian doubles. The download is kept in FOLDER, so a later run
%   reads it from there. The warm-up is dropped.
%   D has t (s from the start of the file), gyr, acc, temp, fs (Hz, from the
%   time stamps), jitter (standard deviation of the time step, s), hours,
%   rowsRead, rowsInFile and byteRange (the range fetched, for the record).
if ~isfolder(folder)
    mkdir(folder);
end
headFile = fullfile(folder, 'static_header.bin');
if ~isfile(headFile)
    fuse.util.download(cfg.url, headFile, '0-1023');
end
h = fuse.data.npy_header(read_bytes(headFile));
if ~strcmp(h.descr, '<f8') || h.fortranOrder || numel(h.shape) ~= 2 || h.shape(2) ~= 8
    error('fuse:data:tumvi', 'Unexpected layout of the static recording: %s, shape %s.', ...
          h.descr, mat2str(h.shape));
end
cols = h.shape(2);
rows = min(h.shape(1), ceil((cfg.warmupSeconds + seconds) * cfg.maxRateHz));
rowBytes = 8 * cols;
range = sprintf('%d-%d', h.offset, h.offset + rows * rowBytes - 1);
dataFile = fullfile(folder, sprintf('static_rows_1_%d.bin', rows));
if ~isfile(dataFile)
    fuse.util.download(cfg.url, dataFile, range);
end
[t, gyr, acc, temp] = read_rows(dataFile, rows, cols);
keep = t >= cfg.warmupSeconds & t < cfg.warmupSeconds + seconds;
d.t = t(keep);
d.gyr = gyr(keep, :);
d.acc = acc(keep, :);
d.temp = temp(keep);
dt = diff(d.t);
if isempty(dt) || any(dt <= 0)
    error('fuse:data:tumvi', 'Time stamps of the static recording are not increasing.');
end
d.fs = (numel(d.t) - 1) / (d.t(end) - d.t(1));
d.jitter = std(dt);
d.hours = (d.t(end) - d.t(1)) / 3600;
d.rowsRead = rows;
d.rowsInFile = h.shape(1);
d.byteRange = range;
end

function b = read_bytes(file)
%READ_BYTES All bytes of a small file.
fid = fopen(file, 'r');
b = fread(fid, Inf, '*uint8');
fclose(fid);
end

function [t, gyr, acc, temp] = read_rows(file, rows, cols)
%READ_ROWS Rows of little-endian doubles, read in blocks to limit memory.
t = zeros(rows, 1);
gyr = zeros(rows, 3);
acc = zeros(rows, 3);
temp = zeros(rows, 1);
fid = fopen(file, 'r', 'ieee-le');
cleanup = onCleanup(@() fclose(fid));
block = 1e6;
done = 0;
while done < rows
    n = min(block, rows - done);
    x = fread(fid, [cols, n], 'double');
    if size(x, 2) ~= n
        error('fuse:data:tumvi', 'The file %s is shorter than %d rows.', file, rows);
    end
    k = done + (1:n);
    t(k) = x(1, :);
    gyr(k, :) = x(2:4, :)';
    acc(k, :) = x(5:7, :)';
    temp(k) = x(8, :);
    done = done + n;
end
end
