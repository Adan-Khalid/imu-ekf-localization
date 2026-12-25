function d = read_broad(file)
%READ_BROAD Load one BROAD trial (.mat file from the data_mat folder).
%   D = fuse.data.read_broad(FILE) returns acc (m/s^2), gyr (rad/s), mag
%   (N-by-3, sensor frame), fs (Hz), q (N-by-4 optical reference orientation,
%   sensor to east-north-up earth frame, NaN where the markers were lost),
%   movement (N-by-1 logical, true during motion phases) and name. Field
%   names follow the dataset's own example code (imu_acc, imu_gyr, imu_mag,
%   sampling_rate, opt_quat, movement).
s = load(file);
need = {'imu_acc', 'imu_gyr', 'imu_mag', 'sampling_rate', 'opt_quat', 'movement'};
missing = need(~isfield(s, need));
if ~isempty(missing)
    error('fuse:data:broad', 'BROAD file %s lacks: %s', file, strjoin(missing, ', '));
end
[~, d.name] = fileparts(file);
d.acc = double(s.imu_acc);
d.gyr = double(s.imu_gyr);
d.mag = double(s.imu_mag);
d.fs = double(s.sampling_rate);
d.q = double(s.opt_quat);
d.movement = logical(s.movement(:));
end
