function file = e08_media(outRoot)
%E08_MEDIA Social preview (1280 x 640 px) from the project's own outputs.
%   FILE = e08_media(OUTROOT) puts the real-robot path drawn by e07_utias
%   (media/utias_art.png) beside the project title and one measured result
%   read from robot/utias_test.csv: the median over the test robots of the
%   EKF's RMS position error, with odometry alone for comparison. Writes and returns
%   media/social_preview.png; returns [] with a note if e07 has no output.
art = fullfile(outRoot, 'media', 'utias_art.png');
csv = fullfile(outRoot, 'robot', 'utias_test.csv');
file = fullfile(outRoot, 'media', 'social_preview.png');
if ~isfile(art) || ~isfile(csv)
    fuse.util.write_csv(table({'UTIAS path or results missing'}, 'VariableNames', {'note'}), ...
                        fullfile(outRoot, 'media', 'social_preview_skipped.csv'));
    file = [];
    return
end
T = readtable(csv);
ekf = median(T.ekf_pos_rmse_m);
odo = median(T.odometry_pos_rmse_m);
navy = [0.04, 0.16, 0.33];
pale = [0.70, 0.82, 1.00];
f = figure('Visible', 'off', 'Position', [0, 0, 1280, 640], 'Color', 'w');
ax = axes(f, 'Position', [0, 0, 1, 1]);
hold(ax, 'on');
patch(ax, [0, 1280, 1280, 0], [0, 0, 640, 640], 'w', 'EdgeColor', 'none');
patch(ax, [742, 1280, 1280, 742], [0, 0, 640, 640], navy, 'EdgeColor', 'none');
axis(ax, [0, 1280, 0, 640]);
axis(ax, 'off');
rows = {600, 'IMU Attitude and', 0.058, 'w', 'bold'
         555, 'EKF Robot Localization', 0.058, 'w', 'bold'
         500, 'Tuned from Measured Sensor Noise', 0.042, pale, 'normal'
         410, sprintf('%.2f m', ekf), 0.150, 'w', 'bold'
         300, 'RMS position error of the EKF,', 0.033, pale, 'normal'
         268, sprintf('median of %d real robot runs', height(T)), 0.033, pale, 'normal'
         236, '(UTIAS), against motion capture', 0.033, pale, 'normal'
         190, sprintf('odometry alone: %.1f m', odo), 0.033, pale, 'normal'
         70, 'MATLAB  |  data: TUM VI, UTIAS, BROAD', 0.028, pale, 'normal'};
for i = 1:size(rows, 1)
    text(ax, 780, rows{i, 1}, rows{i, 2}, 'FontUnits', 'normalized', ...
         'FontSize', rows{i, 3}, 'Color', rows{i, 4}, 'FontWeight', rows{i, 5}, ...
         'VerticalAlignment', 'top');
end
pic = axes(f, 'Position', [0, 0, 0.58, 1]);
image(pic, imread(art));
axis(pic, 'image');
axis(pic, 'off');
res = 96;
for attempt = 1:2
    exportgraphics(f, file, 'Resolution', res);
    img = imread(file);
    if size(img, 2) == 1280
        break
    end
    res = res * 1280 / size(img, 2);
end
close(f);
imwrite(fuse.report.fit_image(img, 640, 1280), file);
end
