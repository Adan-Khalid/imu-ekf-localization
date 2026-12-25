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
patch(ax, [794, 1280, 1280, 794], [0, 0, 640, 640], navy, 'EdgeColor', 'none');
axis(ax, [0, 1280, 0, 640]);
axis(ax, 'off');
rows = {604, 'IMU Attitude and', 0.052, 'w', 'bold'
         563, 'EKF Robot Localization', 0.052, 'w', 'bold'
         512, 'Tuned from Measured Sensor Noise', 0.037, pale, 'normal'
         420, sprintf('%.2f m', ekf), 0.140, 'w', 'bold'
         310, 'RMS position error of the EKF,', 0.031, pale, 'normal'
         280, sprintf('median of %d real robot runs', height(T)), 0.031, pale, 'normal'
         250, '(UTIAS), against motion capture', 0.031, pale, 'normal'
         205, sprintf('odometry alone: %.1f m', odo), 0.031, pale, 'normal'
         66, 'MATLAB  |  data: TUM VI, UTIAS, BROAD', 0.026, pale, 'normal'};
for i = 1:size(rows, 1)
    text(ax, 822, rows{i, 1}, rows{i, 2}, 'FontUnits', 'normalized', ...
         'FontSize', rows{i, 3}, 'Color', rows{i, 4}, 'FontWeight', rows{i, 5}, ...
         'VerticalAlignment', 'top');
end
pic = axes(f, 'Position', [0, 0, 794 / 1280, 1]);
image(pic, imread(art));
axis(pic, 'image');
axis(pic, 'off');
img = print(f, '-RGBImage', '-r96');
close(f);
imwrite(fuse.report.fit_image(img, 640, 1280), file);
end
