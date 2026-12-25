function m = tar_members(bytes)
%TAR_MEMBERS List the members of a POSIX (ustar) tar held in memory.
%   M = fuse.data.tar_members(BYTES) for uint8 BYTES that contain tar
%   blocks (for example the last megabytes of a large archive) returns a
%   struct array with name (prefix and name joined), offset (index in BYTES
%   of the member's first data byte) and size (bytes). The scan steps through
%   512-byte blocks from the first block that carries the 'ustar' magic, so
%   BYTES may start inside an earlier member's data as long as the cut is on
%   a block boundary of the archive; members cut off at the end are dropped.
bytes = uint8(bytes(:)');
n = numel(bytes);
m = struct('name', {}, 'offset', {}, 'size', {});
k = 1;
while k + 511 <= n
    h = bytes(k:k + 511);
    if ~isequal(char(h(258:262)), 'ustar')
        k = k + 512;
        continue
    end
    name = field(h(1:100));
    prefix = field(h(346:500));
    if ~isempty(prefix)
        name = [prefix, '/', name];
    end
    sz = octal(h(125:136));
    if k + 511 + sz <= n
        m(end + 1) = struct('name', name, 'offset', k + 512, 'size', sz); %#ok<AGROW>
    end
    k = k + 512 + ceil(sz / 512) * 512;
end
end

function s = field(b)
%FIELD Text of a NUL-terminated header field.
z = find(b == 0, 1);
if ~isempty(z)
    b = b(1:z - 1);
end
s = char(b);
end

function v = octal(b)
%OCTAL Number in an octal header field.
s = strtrim(field(b));
if isempty(s)
    v = 0;
else
    v = sum((s - '0') .* 8.^(numel(s) - 1:-1:0));
end
end
