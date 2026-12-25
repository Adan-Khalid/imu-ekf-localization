function write_csv(T, file)
%WRITE_CSV Write a table to FILE, creating its folder.
folder = fileparts(file);
if ~isempty(folder) && ~isfolder(folder)
    mkdir(folder);
end
writetable(T, file);
end
