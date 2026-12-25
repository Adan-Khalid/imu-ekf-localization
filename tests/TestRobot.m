classdef TestRobot < matlab.unittest.TestCase
    %TESTROBOT Robot motion and measurement models, Jacobians and the EKF.

    properties
        Cfg
    end

    methods (TestClassSetup)

        function setup(tc)
            root = fileparts(fileparts(mfilename('fullpath')));
            addpath(fullfile(root, 'src'));
            cfg = fuse.util.read_config('robot_sim');
            cfg.duration = 60;
            tc.Cfg = cfg;
        end

    end

    methods (Test)

        function motion_jacobians(tc)
            x = [1.0; -2.0; 0.7; 0.01];
            v = 0.5;
            w = 0.3;
            dt = 0.01;
            [x0, F, G] = fuse.robot.motion(x, v, w, dt);
            h = 1e-7;
            Fn = zeros(4);
            for k = 1:4
                dx = x;
                dx(k) = dx(k) + h;
                Fn(:, k) = (fuse.robot.motion(dx, v, w, dt) - x0) / h;
            end
            Gn = [(fuse.robot.motion(x, v + h, w, dt) - x0) / h, ...
                  (fuse.robot.motion(x, v, w + h, dt) - x0) / h];
            tc.verifyEqual(F, Fn, 'AbsTol', 1e-6);
            tc.verifyEqual(G, Gn, 'AbsTol', 1e-6);
        end

        function range_bearing_jacobian(tc)
            x = [1.0; -2.0; 0.7; 0.0];
            lm = [4, 3];
            [z0, H] = fuse.robot.range_bearing(x, lm);
            h = 1e-7;
            Hn = zeros(2, 4);
            for k = 1:4
                dx = x;
                dx(k) = dx(k) + h;
                Hn(:, k) = (fuse.robot.range_bearing(dx, lm) - z0) / h;
            end
            tc.verifyEqual(H, Hn, 'AbsTol', 1e-6);
        end

        function noise_free_dead_reckoning_follows_truth(tc)
            cfg = tc.Cfg;
            cfg.noise = struct('sigmaV', 0, 'wheelRateNoise', 0, 'Ng', 0, 'Kg', 0, 'sigmaB0', 0, ...
                               'sigmaR', 0, 'sigmaPhiDeg', 0);
            run = fuse.sim.robot_run(cfg, 1);
            x = fuse.robot.dead_reckon(run, 'wheels');
            d = hypot(x(:, 1) - run.truth(:, 1), x(:, 2) - run.truth(:, 2));
            tc.verifyLessThan(max(d), 0.01);
        end

        function ekf_beats_odometry_and_is_consistent(tc)
            % Full-length runs; the comparison and the NEES use the mean over
            % runs, so one unlucky run cannot decide the test.
            cfg = fuse.util.read_config('robot_sim');
            nRuns = 4;
            ekfRmse = zeros(nRuns, 1);
            odoRmse = zeros(nRuns, 1);
            e2 = [];
            for r = 1:nRuns
                run = fuse.sim.robot_run(cfg, 10 + r);
                flt = fuse.robot.make_filter(cfg, 1, 1, run.truth(1, :)', 20 + r);
                est = fuse.robot.run_ekf(run, flt);
                err = run.truth - est.x;
                err(:, 3) = fuse.util.wrap(err(:, 3));
                e2(:, r) = fuse.eval.nees(err, est.P); %#ok<AGROW>
                odo = fuse.robot.dead_reckon(run, 'wheels');
                ekfRmse(r) = sqrt(mean(sum(err(:, 1:2).^2, 2)));
                odoRmse(r) = sqrt(mean(sum((odo(:, 1:2) - run.truth(:, 1:2)).^2, 2)));
            end
            tc.verifyLessThan(mean(ekfRmse), mean(odoRmse));
            tc.verifyGreaterThan(mean(e2(:)), 2.5);
            tc.verifyLessThan(mean(e2(:)), 6.5);
        end

        function gate_rejects_outlier(tc)
            x = [0; 0; 0; 0];
            P = diag([0.01, 0.01, 0.001, 1e-6]);
            R = diag([0.01, 0.001]);
            [x1, P1, nis, used] = fuse.robot.ekf_update(x, P, [9; 0], [5, 0], R, 13.8);
            tc.verifyFalse(used);
            tc.verifyGreaterThan(nis, 13.8);
            tc.verifyEqual(x1, x);
            tc.verifyEqual(P1, P);
        end

    end
end
