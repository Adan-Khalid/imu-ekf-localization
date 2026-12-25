classdef TestQuat < matlab.unittest.TestCase
    %TESTQUAT Quaternion algebra against closed forms.

    methods (TestClassSetup)

        function add_paths(~)
            addpath(fullfile(fileparts(fileparts(mfilename('fullpath'))), 'src'));
        end

    end

    methods (Test)

        function exp_log_round_trip(tc)
            v = [0.3, -1.2, 2.0; 1e-10, 0, 0; 0, 0, 3.1];
            back = fuse.quat.to_rotvec(fuse.quat.from_rotvec(v));
            tc.verifyEqual(back, v, 'AbsTol', 1e-12);
        end

        function known_rotation(tc)
            q = fuse.quat.from_rotvec([0, 0, pi / 2]);
            tc.verifyEqual(fuse.quat.rotate(q, [1, 0, 0]), [0, 1, 0], 'AbsTol', 1e-12);
            tc.verifyEqual(fuse.quat.to_rotm(q) * [1; 0; 0], [0; 1; 0], 'AbsTol', 1e-12);
        end

        function rotm_round_trip(tc)
            s = RandStream('mt19937ar', 'Seed', 1);
            for i = 1:20
                q = fuse.quat.unit(randn(s, 1, 4));
                q = q * sign(q(1));
                tc.verifyEqual(fuse.quat.from_rotm(fuse.quat.to_rotm(q)), q, 'AbsTol', 1e-12);
            end
        end

        function product_matches_matrices(tc)
            s = RandStream('mt19937ar', 'Seed', 2);
            p = fuse.quat.unit(randn(s, 1, 4));
            q = fuse.quat.unit(randn(s, 1, 4));
            R = fuse.quat.to_rotm(fuse.quat.multiply(p, q));
            tc.verifyEqual(R, fuse.quat.to_rotm(p) * fuse.quat.to_rotm(q), 'AbsTol', 1e-12);
        end

        function acc_mag_gives_east_north_up(tc)
            qTrue = fuse.quat.from_rotvec([0.2, -0.4, 1.0]);
            up = fuse.quat.rotate(fuse.quat.conjugate(qTrue), [0, 0, 9.81]);
            mag = fuse.quat.rotate(fuse.quat.conjugate(qTrue), [0, 20, -40]);
            q = fuse.quat.from_acc_mag(up, mag);
            dq = fuse.quat.multiply(q, fuse.quat.conjugate(qTrue));
            tc.verifyLessThan(fuse.quat.angle(dq), 1e-9);
        end

        function tilt_only_from_acc(tc)
            qTrue = fuse.quat.from_rotvec([0.3, 0.1, 0]);
            a = fuse.quat.rotate(fuse.quat.conjugate(qTrue), [0, 0, 9.81]);
            q = fuse.quat.from_acc(a);
            tc.verifyEqual(fuse.quat.rotate(q, a / 9.81), [0, 0, 1], 'AbsTol', 1e-12);
        end

    end
end
