function T = design_calculations(measured, outFile)
%DESIGN_CALCULATIONS Design values derived from the problem statement.
%   T = DESIGN_CALCULATIONS() reads design/problem_statement.json and derives
%   the numbers that fix the design: the length of the static log for the
%   Allan curve, the complementary filter time constant, the Madgwick gain,
%   the drift expected from the two baselines and the chi-square bands of the
%   NEES test. The table is printed and written to
%   reports/design/design_table.csv.
%
%   Inputs under imu_assumed are placeholders. Once the static log is
%   measured, T = DESIGN_CALCULATIONS(MEASURED, OUTFILE) reruns the same
%   formulas with the fields of MEASURED replacing those of imu_assumed and
%   writes the table to OUTFILE.

here = fileparts(mfilename('fullpath'));
root = fileparts(here);
P = jsondecode(fileread(fullfile(here, 'problem_statement.json')));
if nargin < 2
    outFile = fullfile(root, 'reports', 'design', 'design_table.csv');
end
if nargin >= 1 && ~isempty(measured)
    names = fieldnames(measured);
    for i = 1:numel(names)
        P.imu_assumed.(names{i}) = measured.(names{i});
    end
    if isfield(measured, 'imu_fs_hz')
        P.imu.fs_hz = measured.imu_fs_hz;
    end
end

g = P.constants.gravity_mps2;
d2r = pi / 180;
fs = P.imu.fs_hz;
dt = 1 / fs;
rows = cell(0, 5);

% 1. Static log length for the Allan curve. With K non-overlapping
% clusters of length tau, the relative error of the Allan deviation is
% about 1/sqrt(2(K - 1)), so K = 1 + 1/(2 e^2) clusters reach error e.
e = P.allan.max_relative_error;
tauMax = P.allan.tau_max_s;
nClusters = ceil(1 + 1 / (2 * e^2));
tLog = nClusters * tauMax;
rows = add_row(rows, 'allan_clusters_at_tau_max', nClusters, '-', ...
               'K = 1 + 1/(2 e^2)', 'relative error of the Allan deviation');
rows = add_row(rows, 'static_log_length', tLog / 3600, 'h', 'T = K tau_max', 'derived');
rows = add_row(rows, 'static_log_samples', tLog * fs, '-', 'T fs', 'derived');

% 2. Noise densities in SI units (assumed until measured).
Ng = P.imu_assumed.gyro_noise_density_dps_per_rthz * d2r;      % rad/s/sqrt(Hz)
Na = P.imu_assumed.accel_noise_density_ug_per_rthz * 1e-6 * g; % m/s^2/sqrt(Hz)
Bg = P.imu_assumed.gyro_bias_instability_dph * d2r / 3600;     % rad/s
b0 = P.imu_assumed.gyro_turn_on_bias_dps * d2r;                % rad/s

% 3. Complementary filter. Gyro angle random walk over tau is Ng sqrt(tau);
% accelerometer tilt noise averaged over tau is Na / (g sqrt(tau)). They
% are equal at tau = Na / (g Ng).
tauC = Na / (g * Ng);
rows = add_row(rows, 'complementary_time_constant', tauC, 's', ...
               'tau = Na / (g Ng)', 'equal gyro and tilt noise over tau');
rows = add_row(rows, 'complementary_crossover', 1 / (2 * pi * tauC), 'Hz', ...
               'fc = 1 / (2 pi tau)', 'derived');
rows = add_row(rows, 'complementary_alpha', tauC / (tauC + dt), '-', ...
               'alpha = tau / (tau + dt)', 'first-order discrete blend');

% 4. Madgwick gain: beta = sqrt(3/4) times the gyro measurement error, as
% in the example code of the 2010 report, with the error taken as the
% per-sample white noise of the gyro.
sigmaG = Ng * sqrt(fs);
rows = add_row(rows, 'gyro_noise_per_sample', sigmaG / d2r, 'deg/s', ...
               'sigma = Ng sqrt(fs)', 'white rate noise sampled at fs');
rows = add_row(rows, 'madgwick_beta', sqrt(3 / 4) * sigmaG, 'rad/s', ...
               'beta = sqrt(3/4) sigma', 'Madgwick 2010 report, example code');

% 5. Gyro-only heading drift after the evaluation time.
t = P.attitude.eval_time_s;
rows = add_row(rows, 'gyro_only_drift_white_noise', Ng * sqrt(t) / d2r, 'deg', ...
               'Ng sqrt(t)', 'angle random walk');
rows = add_row(rows, 'gyro_only_drift_residual_bias', Bg * t / d2r, 'deg', ...
               'B t', 'bias instability left after calibration');
rows = add_row(rows, 'gyro_only_drift_turn_on_bias', b0 * t / d2r, 'deg', ...
               'b0 t', 'no bias calibration');

% 6. Robot dead reckoning: a constant heading-rate error b makes the
% lateral error grow as v b t^2 / 2.
v = P.robot.speed_mps;
tr = P.robot.duration_s;
rows = add_row(rows, 'odom_gyro_lateral_error_residual_bias', 0.5 * v * Bg * tr^2, ...
               'm', 'v B T^2 / 2', 'gyro heading, calibrated bias');
rows = add_row(rows, 'odom_gyro_lateral_error_turn_on_bias', 0.5 * v * b0 * tr^2, ...
               'm', 'v b0 T^2 / 2', 'gyro heading, no bias estimate');
rows = add_row(rows, 'odom_heading_error_per_loop', P.robot.odom_yaw_scale_error * 360, ...
               'deg', 's 360', 'wheel yaw-rate scale error over one loop');

% 7. NEES bands. The average NEES over N runs of an n-state consistent
% filter is chi-square with n N degrees of freedom, divided by N.
N = P.validation.monte_carlo_runs;
p = P.validation.band_probability;
sets = {'robot', P.robot.states; ...
        'attitude_error', P.validation.attitude_error_states; ...
        'attitude_filter', P.validation.attitude_filter_states};
for i = 1:size(sets, 1)
    n = sets{i, 2};
    lo = chi2_quantile((1 - p) / 2, n * N) / N;
    hi = chi2_quantile((1 + p) / 2, n * N) / N;
    rows = add_row(rows, ['nees_band_low_', sets{i, 1}], lo, '-', ...
                   'chi2((1-p)/2, nN) / N', sprintf('n = %d, N = %d', n, N));
    rows = add_row(rows, ['nees_band_high_', sets{i, 1}], hi, '-', ...
                   'chi2((1+p)/2, nN) / N', sprintf('n = %d, N = %d', n, N));
end

T = cell2table(rows, 'VariableNames', {'quantity', 'value', 'unit', 'formula', 'note'});
fprintf('%s', formattedDisplayText(T, 'SuppressMarkup', true));
outDir = fileparts(outFile);
if ~isfolder(outDir)
    mkdir(outDir);
end
writetable(T, outFile);
end

function rows = add_row(rows, name, value, unit, formula, note)
%ADD_ROW Append one design quantity.
rows(end + 1, :) = {name, value, unit, formula, note};
end

function x = chi2_quantile(p, k)
%CHI2_QUANTILE Chi-square quantile in base MATLAB (no toolbox).
x = 2 * gammaincinv(p, k / 2);
end
