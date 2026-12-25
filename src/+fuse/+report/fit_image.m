function img = fit_image(img, H, W)
%FIT_IMAGE Pad with white or crop an RGB image to H-by-W pixels.
%   IMG = fuse.report.fit_image(IMG, H, W) keeps the top-left corner, so
%   frames exported from the same figure line up even if the export is a
%   pixel or two off in size.
img = img(1:min(end, H), 1:min(end, W), :);
img(end + 1:H, :, :) = 255;
img(:, end + 1:W, :) = 255;
end
