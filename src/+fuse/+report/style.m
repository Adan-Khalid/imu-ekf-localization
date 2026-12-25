function c = style(fig)
%STYLE One figure style for every plot in this repository.
%   C = fuse.report.style(FIG) sets a white background, a readable font size
%   and light grid lines on every axes of FIG (default: current figure), so
%   the PNG reads the same on light and dark pages. C holds the colours:
%     truth     black          baseline   grey
%     odometry  orange         gyro       purple
%     comp      green          madgwick   red
%     ekf       blue           band       light blue (NEES band)
if nargin < 1
    fig = gcf;
end
c = struct('truth', [0, 0, 0], 'baseline', [0.45, 0.45, 0.45], ...
           'odometry', [0.90, 0.50, 0.05], 'gyro', [0.50, 0.30, 0.70], ...
           'comp', [0.10, 0.60, 0.30], 'madgwick', [0.80, 0.15, 0.15], ...
           'ekf', [0.00, 0.35, 0.75], 'band', [0.75, 0.85, 0.97]);
if isempty(fig)
    return
end
set(fig, 'Color', 'w');
ax = findall(fig, 'Type', 'axes');
for i = 1:numel(ax)
    set(ax(i), 'FontSize', 11, 'Color', 'w', 'XColor', [0.15, 0.15, 0.15], ...
        'YColor', [0.15, 0.15, 0.15], 'GridAlpha', 0.15, 'Box', 'on');
    grid(ax(i), 'on');
end
end
