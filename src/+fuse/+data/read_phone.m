function d = read_phone(file)
%READ_PHONE Load a MATLAB Mobile sensor log.
%   D = fuse.data.read_phone(FILE) expects the timetables Acceleration,
%   AngularVelocity and (optionally) MagneticField with columns X, Y, Z, as
%   saved by MATLAB Mobile's sensor logging. All time stamps are measured
%   from one common origin (the earliest sample of any sensor). D has:
%     raw.gyr, raw.acc, raw.mag  each sensor on its own time stamps, with
%                                fields t (s), x (N-by-3), fs (1 / median
%                                step) and jitter (std of the step); use
%                                these for noise analysis, since
%                                interpolation would lower the white noise
%     t, gyr                     gyro time stamps and rate (rad/s)
%     acc, mag                   acceleration (m/s^2) and field (microtesla)
%                                interpolated to the gyro time stamps, for
%                                the filters
%     fs, jitter                 of the gyro
%   The reader stops with the variable names found if the layout differs.
s = load(file);
if ~isfield(s, 'AngularVelocity') || ~isfield(s, 'Acceleration')
    error('fuse:data:phone', 'Unexpected log layout in %s. Variables: %s', file, ...
          strjoin(fieldnames(s), ', '));
end
names = {'gyr', 'AngularVelocity'; 'acc', 'Acceleration'; 'mag', 'MagneticField'};
present = cellfun(@(f) isfield(s, f), names(:, 2));
names = names(present, :);
t0 = Inf;
for i = 1:size(names, 1)
    t0 = min(t0, first_time(s.(names{i, 2})));
end
for i = 1:size(names, 1)
    [t, x] = sensor(s.(names{i, 2}), t0);
    step = diff(t);
    d.raw.(names{i, 1}) = struct('t', t, 'x', x, 'fs', 1 / median(step), 'jitter', std(step));
end
d.t = d.raw.gyr.t;
d.gyr = d.raw.gyr.x;
d.fs = d.raw.gyr.fs;
d.jitter = d.raw.gyr.jitter;
d.acc = interp1(d.raw.acc.t, d.raw.acc.x, d.t, 'linear', 'extrap');
d.mag = [];
if isfield(d.raw, 'mag')
    d.mag = interp1(d.raw.mag.t, d.raw.mag.x, d.t, 'linear', 'extrap');
end
end

function t0 = first_time(tt)
%FIRST_TIME Earliest row time of a timetable, in seconds of its own clock.
rt = tt.Properties.RowTimes;
if isdatetime(rt)
    t0 = posixtime(min(rt));
else
    t0 = seconds(min(rt));
end
end

function [t, x] = sensor(tt, t0)
%SENSOR Time stamps (s from T0) and X, Y, Z columns of one sensor timetable.
if ~istimetable(tt)
    error('fuse:data:phone', 'Expected a timetable, found %s.', class(tt));
end
rt = tt.Properties.RowTimes;
if isdatetime(rt)
    t = posixtime(rt) - t0;
else
    t = seconds(rt) - t0;
end
x = [tt.X, tt.Y, tt.Z];
[t, i] = unique(t(:));
x = double(x(i, :));
end
