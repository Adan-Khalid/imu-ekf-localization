function download(url, file, range)
%DOWNLOAD Fetch URL into FILE with curl (http, https and ftp).
%   fuse.util.download(URL, FILE). On Linux (MATLAB Online) curl runs with
%   MATLAB's own library path removed, because MATLAB's bundled libcurl
%   breaks the system curl there. The download goes to a temporary name and
%   is renamed only when it completes.
%
%   fuse.util.download(URL, FILE, RANGE) fetches only a byte range, with
%   RANGE in curl's form: 'A-B' (bytes A to B, counted from 0) or '-N' (the
%   last N bytes). The server must support range requests; the size of the
%   result is checked against an 'A-B' range.
rangeOpt = '';
if nargin > 2 && ~isempty(range)
    rangeOpt = sprintf('-r %s ', range);
end
part = [file, '.part'];
if isunix
    cmd = sprintf('env -u LD_LIBRARY_PATH curl -sSL --fail --retry 3 %s-o "%s" "%s"', ...
                  rangeOpt, part, url);
else
    cmd = sprintf('curl -sSL --fail --retry 3 %s-o "%s" "%s"', rangeOpt, part, url);
end
[status, msg] = system(cmd);
if status ~= 0 || ~isfile(part)
    if isfile(part)
        delete(part);
    end
    error('fuse:util:download', 'Download failed (%d): %s\n%s', status, url, msg);
end
if ~isempty(rangeOpt)
    ab = sscanf(range, '%d-%d');
    info = dir(part);
    if numel(ab) == 2 && info.bytes ~= ab(2) - ab(1) + 1
        delete(part);
        error('fuse:util:download', 'Range %s of %s returned %d bytes.', range, url, info.bytes);
    end
end
movefile(part, file);
end
