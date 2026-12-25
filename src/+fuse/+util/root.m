function r = root()
%ROOT Folder of this repository (two levels above src/+fuse/+util).
here = fileparts(mfilename('fullpath'));
r = fileparts(fileparts(fileparts(here)));
end
