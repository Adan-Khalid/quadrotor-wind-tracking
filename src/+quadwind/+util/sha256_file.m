function h = sha256_file(file)
%SHA256_FILE  SHA-256 of a file's bytes, as 64 lowercase hex characters.
%   Without Java the system tool hashes the file directly (quadwind.util.sha256_system).
if ~isfile(file)
    error('quadwind:util:noFile', 'cannot open %s', file);
end
if ~usejava('jvm')
    h = quadwind.util.sha256_system(file);
    return
end
fid = fopen(file, 'r');
if fid < 0
    error('quadwind:util:noFile', 'cannot open %s', file);
end
cleanup = onCleanup(@() fclose(fid));
bytes = fread(fid, inf, '*uint8');
h = quadwind.util.sha256_bytes(bytes);
end
