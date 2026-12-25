function save_figure(fig, file)
%SAVE_FIGURE Style, save as a 150 dpi PNG and close a figure.
%   fuse.report.save_figure(FIG, FILE) applies fuse.report.style, writes FILE
%   (folders are created) and checks that the file is not empty.
fuse.report.style(fig);
folder = fileparts(file);
if ~isempty(folder) && ~isfolder(folder)
    mkdir(folder);
end
drawnow;
exportgraphics(fig, file, 'Resolution', 150, 'BackgroundColor', 'white');
close(fig);
info = dir(file);
if isempty(info) || info.bytes < 1000
    error('fuse:report:empty', 'Figure %s was not written.', file);
end
end
