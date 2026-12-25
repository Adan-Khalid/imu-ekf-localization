function download(url, file)
%DOWNLOAD Fetch URL into FILE with curl (http, https and ftp).
%   fuse.util.download(URL, FILE). On Linux (MATLAB Online) curl runs with
%   MATLAB's own library path removed, because MATLAB's bundled libcurl
%   breaks the system curl there. The download goes to a temporary name and
%   is renamed only when it completes.
part = [file, '.part'];
if isunix
    cmd = sprintf('env -u LD_LIBRARY_PATH curl -sSL --fail --retry 3 -o "%s" "%s"', part, url);
else
    cmd = sprintf('curl -sSL --fail --retry 3 -o "%s" "%s"', part, url);
end
[status, msg] = system(cmd);
if status ~= 0 || ~isfile(part)
    if isfile(part)
        delete(part);
    end
    error('fuse:util:download', 'Download failed (%d): %s\n%s', status, url, msg);
end
movefile(part, file);
end
