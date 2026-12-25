classdef TestAllan < matlab.unittest.TestCase
    %TESTALLAN Allan deviation against its closed forms for known noise.

    methods (TestClassSetup)

        function add_paths(~)
            addpath(fullfile(fileparts(fileparts(mfilename('fullpath'))), 'src'));
        end

    end

    methods (Test)

        function white_noise_slope_and_level(tc)
            fs = 100;
            density = 1e-3;
            x = fuse.sim.white_noise(2e5, fs, density, 0, 11);
            [s, tau] = fuse.allan.adev(x, fs);
            theory = density ./ sqrt(tau);
            k = tau <= 20;
            tc.verifyEqual(s(k), theory(k), 'RelTol', 0.2);
            fit = fuse.allan.fit_noise(tau, s);
            tc.verifyEqual(fit.N, density, 'RelTol', 0.05);
        end

        function random_walk_slope(tc)
            fs = 50;
            kRw = 1e-4;
            x = fuse.sim.white_noise(3e5, fs, 1e-5, kRw, 12);
            [s, tau] = fuse.allan.adev(x, fs);
            fit = fuse.allan.fit_noise(tau, s);
            tc.verifyEqual(fit.K, kRw, 'RelTol', 0.3);
        end

        function constant_offset_has_no_effect(tc)
            x = fuse.sim.white_noise(1e4, 100, 1e-3, 0, 13);
            s1 = fuse.allan.adev(x, 100, [1; 10; 100]);
            s2 = fuse.allan.adev(x + 5, 100, [1; 10; 100]);
            tc.verifyEqual(s2, s1, 'RelTol', 1e-9);
        end

    end
end
