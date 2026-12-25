function h = npy_header(bytes)
%NPY_HEADER Parse the header of a NumPy .npy file (format versions 1 to 3).
%   H = fuse.data.npy_header(BYTES) for the first bytes of the file (uint8,
%   at least the whole header) returns descr (for example '<f8'),
%   fortranOrder (logical), shape (row vector) and offset (bytes before the
%   data). Layout: the magic \x93NUMPY, two version bytes, the header
%   length (2 bytes in version 1, 4 bytes in versions 2 and 3, little
%   endian), then a Python dict literal padded with spaces.
bytes = uint8(bytes(:)');
magic = uint8([147, 'NUMPY']);
if numel(bytes) < 10 || ~isequal(bytes(1:6), magic)
    error('fuse:data:npy', 'Not a .npy file.');
end
major = double(bytes(7));
if major == 1
    len = double(typecast(bytes(9:10), 'uint16'));
    start = 11;
else
    len = double(typecast(bytes(9:12), 'uint32'));
    start = 13;
end
if numel(bytes) < start + len - 1
    error('fuse:data:npy', 'The header is longer than the bytes given.');
end
txt = char(bytes(start:start + len - 1));
h.descr = char(regexp(txt, '''descr'':\s*''([^'']+)''', 'tokens', 'once'));
h.fortranOrder = ~isempty(regexp(txt, '''fortran_order'':\s*True', 'once'));
shape = regexp(txt, '''shape'':\s*\(([^)]*)\)', 'tokens', 'once');
if isempty(h.descr) || isempty(shape)
    error('fuse:data:npy', 'Header without descr or shape: %s', txt);
end
h.shape = sscanf(strrep(shape{1}, ',', ' '), '%f')';
h.offset = start + len - 1;
end
