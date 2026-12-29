function h = digest_file(file, algorithm)
%DIGEST_FILE  Hash of a file's bytes, as lowercase hex characters.
%   h = quadwind.util.digest_file(file, algorithm) with algorithm 'md5', 'sha256' or
%   'git_blob_sha1'. The last is the SHA-1 that git and GitHub give a file: the hash of
%   'blob ', the size in bytes, a zero byte and then the content. Uses Java's
%   MessageDigest, so MATLAB must run with Java.
if ~isfile(file)
    error('quadwind:util:noFile', 'cannot open %s', file);
end
if ~usejava('jvm')
    error('quadwind:util:noJava', 'digest_file needs MATLAB with Java');
end
fid = fopen(file, 'r');
if fid < 0
    error('quadwind:util:noFile', 'cannot open %s', file);
end
bytes = fread(fid, inf, '*uint8');
fclose(fid);
prefix = uint8([]);
switch lower(algorithm)
    case 'md5'
        name = 'MD5';
    case 'sha256'
        name = 'SHA-256';
    case 'git_blob_sha1'
        name = 'SHA-1';
        prefix = uint8([sprintf('blob %d', numel(bytes)), 0]);
    otherwise
        error('quadwind:util:digest', 'unknown hash %s', algorithm);
end
md = java.security.MessageDigest.getInstance(name);
data = [prefix(:); bytes(:)];
% Java refuses an empty array as the byte[] argument; no bytes means no update.
if ~isempty(data)
    md.update(typecast(data, 'int8'));
end
d = typecast(md.digest(), 'uint8');
h = lower(reshape(dec2hex(d, 2).', 1, []));
end
