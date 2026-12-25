function mn = measured_noise(outRoot, assumed, sources)
%MEASURED_NOISE IMU noise for the simulations, from the measured results.
%   MN = fuse.sim.measured_noise(OUTROOT, ASSUMED) returns the gyro white
%   noise Ng (rad/s/sqrt(Hz)), gyro bias random walk Kb (rad/s/sqrt(s)) and
%   accelerometer white noise Na (m/s^2/sqrt(Hz)) for the simulated sensor,
%   taken from the first source that exists:
%     1. the phone's Allan analysis, OUTROOT/allan/phone_noise.csv (median
%        over the three axes); Kb only if its slope was found
%     2. the BROAD rest phases, OUTROOT/attitude/broad_noise.csv (white
%        noise only; the rests are too short for Kb)
%     3. ASSUMED, a struct with fields Ng, Kb, Na
%   A value a source does not give keeps its ASSUMED value. MN.source and
%   MN.kb_source name where the values came from, so a report can say it.
%   SOURCES (optional, default {'phone', 'broad'}) limits the sources, for
%   example {'phone'} when the values must describe the phone itself.
mn = struct('source', 'assumed', 'Ng', assumed.Ng, 'Na', assumed.Na, ...
            'kb_source', 'assumed', 'Kb', assumed.Kb);
if nargin < 3
    sources = {'phone', 'broad'};
end
phone = fullfile(outRoot, 'allan', 'phone_noise.csv');
broad = fullfile(outRoot, 'attitude', 'broad_noise.csv');
if ismember('phone', sources) && isfile(phone)
    T = readtable(phone, 'TextType', 'char');
    gyr = strcmp(T.sensor, 'gyro');
    acc = strcmp(T.sensor, 'accel');
    ng = median(T.white_density(gyr), 'omitnan');
    if isfinite(ng)
        mn.source = 'phone';
        mn.Ng = ng;
        na = median(T.white_density(acc), 'omitnan');
        if isfinite(na)
            mn.Na = na;
        end
        kb = median(T.rate_random_walk(gyr), 'omitnan');
        if isfinite(kb)
            mn.Kb = kb;
            mn.kb_source = 'phone';
        end
        return
    end
end
if ismember('broad', sources) && isfile(broad)
    T = readtable(broad);
    if isfinite(T.Ng(1))
        mn.source = 'broad';
        mn.Ng = T.Ng(1);
        if isfinite(T.Na(1))
            mn.Na = T.Na(1);
        end
    end
end
end
