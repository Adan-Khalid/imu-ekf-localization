function cfg = read_config(name)
%READ_CONFIG Read config/<NAME>.json of this repository.
root = fuse.util.root();
cfg = jsondecode(fileread(fullfile(root, 'config', [name, '.json'])));
end
