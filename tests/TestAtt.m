classdef TestAtt < matlab.unittest.TestCase
    %TESTATT Attitude filters on simulated motion with known orientation.

    properties
        Cfg
    end

    methods (TestClassSetup)

        function setup(tc)
            root = fileparts(fileparts(mfilename('fullpath')));
            addpath(fullfile(root, 'src'));
            cfg = fuse.util.read_config('attitude_sim');
            cfg.duration = 20;
            tc.Cfg = cfg;
        end

    end

    methods (Test)

        function noise_free_filters_stay_exact(tc)
            cfg = tc.Cfg;
            cfg.noise = struct('Ng', 0, 'Kb', 0, 'b0', [0, 0, 0], 'Na', 0, 'Nm', 0);
            sim = fuse.sim.attitude_motion(cfg, 1);
            q0 = sim.q(1, :);
            prm = struct('Ng', 1e-4, 'Kb', 1e-6, 'Na', 1e-3, 'sigmaTheta0', 1e-3, ...
                         'sigmaB0', 1e-4, 'g', cfg.g);
            e6 = fuse.att.ekf(sim.acc, sim.gyr, [], sim.fs, prm, q0);
            e9 = fuse.att.ekf(sim.acc, sim.gyr, sim.mag, sim.fs, prm, q0);
            est = {fuse.att.gyro_only(sim.gyr, sim.fs, q0), ...
                   fuse.att.complementary(sim.acc, sim.gyr, [], sim.fs, 1, q0), ...
                   fuse.att.complementary(sim.acc, sim.gyr, sim.mag, sim.fs, 1, q0), ...
                   fuse.att.madgwick(sim.acc, sim.gyr, [], sim.fs, 0.01, q0), ...
                   fuse.att.madgwick(sim.acc, sim.gyr, sim.mag, sim.fs, 0.01, q0), ...
                   e6.q, e9.q};
            names = {'gyro', 'comp6', 'comp9', 'madg6', 'madg9', 'ekf6', 'ekf9'};
            % The report's Madgwick compares sample k with the estimate of
            % step k-1, so it may lead the truth by up to max|w| dt plus its
            % own correction step 2 beta dt; with the gyro step first it is
            % exact like the others.
            dt = 1 / sim.fs;
            lagBound = 1.1 * (max(sqrt(sum(sim.gyr.^2, 2))) + 2 * 0.01) * dt * 180 / pi;
            bound = [0.05, 0.05, 0.05, lagBound, lagBound, 0.05, 0.05];
            for i = 1:numel(est)
                [~, ~, tot] = fuse.eval.attitude_errors(est{i}, sim.q);
                tc.verifyLessThan(max(tot) * 180 / pi, bound(i), names{i});
            end
            for useMag = [false, true]
                mag = [];
                if useMag
                    mag = sim.mag;
                end
                qp = fuse.att.madgwick(sim.acc, sim.gyr, mag, sim.fs, 0.01, q0, 'predict_first');
                [~, ~, tot] = fuse.eval.attitude_errors(qp, sim.q);
                tc.verifyLessThan(max(tot) * 180 / pi, 0.05, 'madgwick predict_first');
            end
        end

        function filters_correct_a_tilt_error(tc)
            cfg = tc.Cfg;
            sim = fuse.sim.attitude_motion(cfg, 2);
            q0 = fuse.quat.multiply(sim.q(1, :), fuse.quat.from_rotvec([0.1, -0.1, 0]));
            prm = struct('Ng', cfg.noise.Ng, 'Kb', cfg.noise.Kb, 'Na', cfg.noise.Na, ...
                         'sigmaTheta0', 0.2, 'sigmaB0', 0.01, 'g', cfg.g);
            e6 = fuse.att.ekf(sim.acc, sim.gyr, [], sim.fs, prm, q0);
            est = {fuse.att.complementary(sim.acc, sim.gyr, [], sim.fs, 1, q0), ...
                   fuse.att.madgwick(sim.acc, sim.gyr, [], sim.fs, 0.1, q0, 'predict_first'), ...
                   e6.q};
            for i = 1:numel(est)
                [~, inc] = fuse.eval.attitude_errors(est{i}, sim.q);
                tc.verifyLessThan(mean(inc(end - 100:end)) * 180 / pi, 0.5);
            end
        end

        function madgwick_jacobians(tc)
            s = RandStream('mt19937ar', 'Seed', 4);
            q = fuse.quat.unit(randn(s, 1, 4));
            a = fuse.quat.unit(randn(s, 1, 3));
            m = fuse.quat.unit(randn(s, 1, 3));
            h = 1e-7;
            [f0, J] = fuse.att.madgwick_gravity_error(q, a);
            [g0, Jb] = fuse.att.madgwick_field_error(q, m, 0.4, -0.8);
            Jn = zeros(3, 4);
            Jbn = zeros(3, 4);
            for k = 1:4
                dq = q;
                dq(k) = dq(k) + h;
                Jn(:, k) = (fuse.att.madgwick_gravity_error(dq, a) - f0) / h;
                Jbn(:, k) = (fuse.att.madgwick_field_error(dq, m, 0.4, -0.8) - g0) / h;
            end
            tc.verifyEqual(J, Jn, 'AbsTol', 1e-5);
            tc.verifyEqual(Jb, Jbn, 'AbsTol', 1e-5);
        end

        function heading_jacobian(tc)
            % The heading of the field rotated by q * exp(d) moves by -H d.
            s = RandStream('mt19937ar', 'Seed', 5);
            q = fuse.quat.unit(randn(s, 1, 4));
            m = [0.3, -0.8, 0.5];
            [nu0, H] = fuse.att.heading_update(q, m);
            h = 1e-7;
            Hn = zeros(1, 3);
            for k = 1:3
                d = zeros(1, 3);
                d(k) = h;
                nu1 = fuse.att.heading_update(fuse.quat.multiply(q, fuse.quat.from_rotvec(d)), m);
                Hn(k) = -fuse.util.wrap(nu1 - nu0) / h;
            end
            tc.verifyEqual(H, Hn, 'AbsTol', 1e-5);
        end

        function heading_innovation_zero_at_truth(tc)
            q = fuse.quat.from_rotvec([0.2, -0.3, 0.9]);
            m = fuse.quat.rotate(fuse.quat.conjugate(q), [0, 20, -40]);
            tc.verifyEqual(fuse.att.heading_update(q, m), 0, 'AbsTol', 1e-12);
        end

        function madgwick_gravity_error_is_zero_at_truth(tc)
            q = fuse.quat.from_rotvec([0.4, -0.3, 1.1]);
            a = fuse.quat.rotate(fuse.quat.conjugate(q), [0, 0, 1]);
            tc.verifyEqual(fuse.att.madgwick_gravity_error(q, a), zeros(3, 1), 'AbsTol', 1e-12);
        end

        function ekf_nees_near_three(tc)
            % Consistency of the attitude EKF with correctly set noise, a few runs.
            cfg = tc.Cfg;
            fl = cfg.filter;
            prm = struct('Ng', cfg.noise.Ng, 'Kb', cfg.noise.Kb, 'Na', cfg.noise.Na, ...
                         'sigmaPsi', fl.sigmaPsiDeg * pi / 180, 'sigmaTheta0', fl.sigmaTheta0, ...
                         'sigmaB0', fl.sigmaB0, 'g', cfg.g);
            e2 = [];
            for r = 1:4
                sim = fuse.sim.attitude_motion(cfg, 100 + r);
                s = RandStream('mt19937ar', 'Seed', 200 + r);
                d0 = fuse.quat.from_rotvec(fl.sigmaTheta0 * randn(s, 1, 3));
                q0 = fuse.quat.multiply(sim.q(1, :), d0);
                out = fuse.att.ekf(sim.acc, sim.gyr, sim.mag, sim.fs, prm, q0);
                e2 = [e2; fuse.eval.attitude_nees(out.q, out.Ptheta, sim.q, 'full')]; %#ok<AGROW>
            end
            tc.verifyGreaterThan(mean(e2), 1.5);
            tc.verifyLessThan(mean(e2), 6);
        end

    end
end
