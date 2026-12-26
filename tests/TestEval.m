classdef TestEval < matlab.unittest.TestCase
    %TESTEVAL Chi-square quantiles, NEES and the BROAD error definitions.

    methods (TestClassSetup)

        function add_paths(~)
            addpath(fullfile(fileparts(fileparts(mfilename('fullpath'))), 'src'));
        end

    end

    methods (Test)

        function chi2_table_values(tc)
            % Tabulated quantiles of the chi-square distribution.
            tc.verifyEqual(fuse.eval.chi2_quantile(0.95, 2), 5.9915, 'AbsTol', 1e-4);
            tc.verifyEqual(fuse.eval.chi2_quantile(0.975, 4), 11.1433, 'AbsTol', 1e-4);
            tc.verifyEqual(fuse.eval.chi2_quantile(0.025, 4), 0.4844, 'AbsTol', 1e-4);
        end

        function band_contains_n(tc)
            b = fuse.eval.chi2_band(4, 50);
            tc.verifyLessThan(b(1), 4);
            tc.verifyGreaterThan(b(2), 4);
        end

        function nees_of_gaussian_errors(tc)
            s = RandStream('mt19937ar', 'Seed', 3);
            P = [2, 0.5; 0.5, 1];
            n = 20000;
            e = randn(s, n, 2) * chol(P);
            e2 = fuse.eval.nees(e, repmat(P, 1, 1, n));
            tc.verifyEqual(mean(e2), 2, 'AbsTol', 0.05);
        end

        function heading_and_inclination(tc)
            qRef = fuse.quat.from_rotvec([0.1, 0.2, 0.3]);
            qHead = fuse.quat.multiply(fuse.quat.from_rotvec([0, 0, 0.2]), qRef);
            [h, inc] = fuse.eval.attitude_errors(qHead, qRef);
            tc.verifyEqual([h, inc], [0.2, 0], 'AbsTol', 1e-12);
            qTilt = fuse.quat.multiply(fuse.quat.from_rotvec([0.15, 0, 0]), qRef);
            [h, inc] = fuse.eval.attitude_errors(qTilt, qRef);
            tc.verifyEqual([h, inc], [0, 0.15], 'AbsTol', 1e-12);
        end

        function missing_reference_gives_nan(tc)
            qRef = [fuse.quat.from_rotvec([0.1, 0.2, 0.3]); nan(1, 4)];
            qEst = fuse.quat.from_rotvec([0.1, 0.2, 0.35]);
            [h, inc, tot] = fuse.eval.attitude_errors([qEst; qEst], qRef);
            tc.verifyTrue(all(isfinite([h(1), inc(1), tot(1)])));
            tc.verifyTrue(all(isnan([h(2), inc(2), tot(2)])));
        end

        function attitude_nees_of_known_error(tc)
            qRef = fuse.quat.from_rotvec([0.2, -0.1, 0.4]);
            d = [0.01, -0.02, 0.005];
            qEst = fuse.quat.multiply(qRef, fuse.quat.from_rotvec(-d));
            P = diag([1e-4, 4e-4, 1e-4]);
            e2 = fuse.eval.attitude_nees(qEst, P, qRef, 'full');
            tc.verifyEqual(e2, d * (P \ d'), 'RelTol', 1e-6);
        end

        function t_table_values(tc)
            % Tabulated two-sided 95 % values of Student's t.
            tc.verifyEqual(fuse.eval.t_quantile(0.975, 10), 2.2281, 'AbsTol', 1e-4);
            tc.verifyEqual(fuse.eval.t_quantile(0.975, 49), 2.0096, 'AbsTol', 1e-4);
        end

        function percentile_values(tc)
            x = [4, 1, 3, 2, NaN];
            tc.verifyEqual(fuse.eval.percentile(x, 50), 2.5, 'AbsTol', 1e-12);
            tc.verifyEqual(fuse.eval.percentile(x, [0, 100]), [1, 4], 'AbsTol', 1e-12);
        end

        function nees_test_on_optimal_linear_filter(tc)
            % A constant-velocity Kalman filter that matches its simulator
            % exactly must pass the NEES test: a check of the test itself.
            s = RandStream('mt19937ar', 'Seed', 6);
            dt = 0.1;
            F = [1, dt; 0, 1];
            Q = 0.01 * [dt^3 / 3, dt^2 / 2; dt^2 / 2, dt];
            H = [1, 0];
            R = 0.25;
            nSteps = 200;
            nRuns = 50;
            e2 = zeros(nSteps, nRuns);
            L = chol(Q, 'lower');
            for r = 1:nRuns
                P = eye(2);
                x = chol(P, 'lower') * randn(s, 2, 1);
                xh = [0; 0];
                for k = 1:nSteps
                    x = F * x + L * randn(s, 2, 1);
                    xh = F * xh;
                    P = F * P * F' + Q;
                    z = H * x + sqrt(R) * randn(s);
                    K = P * H' / (H * P * H' + R);
                    xh = xh + K * (z - H * xh);
                    P = (eye(2) - K * H) * P;
                    e = x - xh;
                    e2(k, r) = e' * (P \ e);
                end
            end
            res = fuse.eval.nees_test(e2, 2);
            tc.verifyTrue(res.pass);
            tc.verifyGreaterThan(res.shareInBand, 0.85);
            bad = fuse.eval.nees_test(4 * e2, 2);
            tc.verifyFalse(bad.pass);
        end

        function allan_reading_is_nan_without_slope(tc)
            tau = logspace(-2, 3, 40)';
            fit = fuse.allan.fit_noise(tau, 1e-3 ./ sqrt(tau));
            tc.verifyEqual(fit.N, 1e-3, 'RelTol', 1e-9);
            tc.verifyTrue(isnan(fit.K));
        end

        function measured_noise_sources(tc)
            % TUM VI Allan values first, then BROAD, then the assumed values.
            root = tempname;
            tc.addTeardown(@() rmdir(root, 's'));
            assumed = struct('Ng', 1, 'Kb', 2, 'Na', 3);
            mn = fuse.sim.measured_noise(root, assumed);
            tc.verifyEqual({mn.source, mn.Ng, mn.Kb, mn.Na}, {'assumed', 1, 2, 3});
            fuse.util.write_csv(table(4e-4, 5e-3, 3, 100, 'VariableNames', ...
                                      {'Ng', 'Na', 'restSegments', 'fs'}), ...
                                fullfile(root, 'attitude', 'broad_noise.csv'));
            mn = fuse.sim.measured_noise(root, assumed);
            tc.verifyEqual({mn.source, mn.Ng, mn.Na, mn.kb_source, mn.Kb}, ...
                           {'broad', 4e-4, 5e-3, 'assumed', 2});
            T = table({'gyro'; 'gyro'; 'gyro'; 'accel'; 'accel'; 'accel'}, ...
                      [1e-4; 2e-4; 3e-4; 1e-3; 2e-3; 3e-3], [1e-6; NaN; 3e-6; NaN; NaN; NaN], ...
                      'VariableNames', {'sensor', 'white_density', 'rate_random_walk'});
            fuse.util.write_csv(T, fullfile(root, 'allan', 'tumvi_noise.csv'));
            mn = fuse.sim.measured_noise(root, assumed);
            tc.verifyEqual({mn.source, mn.kb_source}, {'tumvi', 'tumvi'});
            tc.verifyEqual([mn.Ng, mn.Na, mn.Kb], [2e-4, 2e-3, 2e-6], 'RelTol', 1e-12);
            mn = fuse.sim.measured_noise(root, assumed, {'broad'});
            tc.verifyEqual(mn.source, 'broad');
        end

        function design_table_runs(tc)
            root = fileparts(fileparts(mfilename('fullpath')));
            addpath(fullfile(root, 'design'));
            out = fullfile(tempdir, 'imuekf_design_test.csv');
            T = design_calculations([], out);
            k = strcmp(T.quantity, 'allan_clusters_at_tau_max');
            tc.verifyEqual(T.value(k), 9);
        end

    end
end
