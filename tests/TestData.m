classdef TestData < matlab.unittest.TestCase
    %TESTDATA Readers of the downloaded formats, on small files built here.

    methods (TestClassSetup)

        function add_paths(~)
            addpath(fullfile(fileparts(fileparts(mfilename('fullpath'))), 'src'));
        end

    end

    methods (Test)

        function npy_header_is_parsed(tc)
            dict = '{''descr'': ''<f8'', ''fortran_order'': False, ''shape'': (79964381, 8), }';
            pad = 64 - mod(10 + numel(dict) + 1, 64);
            txt = [dict, repmat(' ', 1, pad), newline];
            bytes = [uint8([147, 'NUMPY', 1, 0]), typecast(uint16(numel(txt)), 'uint8'), ...
                     uint8(txt), zeros(1, 16, 'uint8')];
            h = fuse.data.npy_header(bytes);
            tc.verifyEqual(h.descr, '<f8');
            tc.verifyFalse(h.fortranOrder);
            tc.verifyEqual(h.shape, [79964381, 8]);
            tc.verifyEqual(h.offset, 10 + numel(txt));
            tc.verifyEqual(mod(h.offset, 64), 0);
        end

        function npy_rejects_other_files(tc)
            tc.verifyError(@() fuse.data.npy_header(uint8('PK0123456789')), 'fuse:data:npy');
        end

        function tar_members_found_after_a_cut(tc)
            b = uint8(sprintf('# timestamp[ns] w.x\n1 2 3\n'));
            c = uint8('x,y');
            tarBytes = [member('seq/mav0/cam1/data/1.png', zeros(1, 1500, 'uint8')), ...
                        member('seq/dso/imu.txt', b), member('seq/dso/gt_imu.csv', c), ...
                        zeros(1, 1024, 'uint8')];
            cut = tarBytes(1025:end);
            m = fuse.data.tar_members(cut);
            tc.verifyEqual({m.name}, {'seq/dso/imu.txt', 'seq/dso/gt_imu.csv'});
            tc.verifyEqual(cut(m(1).offset:m(1).offset + m(1).size - 1), b);
            tc.verifyEqual(cut(m(2).offset:m(2).offset + m(2).size - 1), c);
        end

        function quaternion_interpolation_and_gaps(tc)
            tRef = [0; 1; 2; 5];
            ang = [0; 0.2; 0.4; 1.0];
            qRef = [cos(ang / 2), zeros(4, 2), sin(ang / 2)];
            qRef(2, :) = -qRef(2, :);
            q = fuse.quat.interp(tRef, qRef, [-0.5; 0.5; 1.5; 3; 5], 1.5);
            % Outside the reference and inside its gap (2 s to 5 s) there is no value.
            tc.verifyTrue(all(isnan(q([1, 4, 5], :)), 'all'));
            tc.verifyEqual(fuse.quat.angle(q(2, :)), 0.1, 'AbsTol', 1e-3);
            tc.verifyEqual(fuse.quat.angle(q(3, :)), 0.3, 'AbsTol', 1e-3);
        end

    end
end

function out = member(name, data)
    %MEMBER One ustar header block and the data padded to whole blocks.
    h = zeros(1, 512, 'uint8');
    h(1:numel(name)) = uint8(name);
    h(101:107) = uint8('0000644');
    sz = sprintf('%011o', numel(data));
    h(125:135) = uint8(sz);
    h(157) = uint8('0');
    h(258:263) = uint8(['ustar', 0]);
    h(264:265) = uint8('00');
    pad = zeros(1, mod(-numel(data), 512), 'uint8');
    out = [h, uint8(data(:)'), pad];
end
