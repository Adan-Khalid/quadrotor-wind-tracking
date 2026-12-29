function file = fetch_resource(url, file, bytes, hashName, hashValue)
%FETCH_RESOURCE  Download a file once and check its size and hash before it is used.
%   file = quadwind.report.fetch_resource(url, file, bytes, hashName, hashValue) returns
%   file after checking that it has the given size in bytes and hash (hashName 'md5',
%   'sha256' or 'git_blob_sha1', see quadwind.util.digest_file). A missing or different
%   file is downloaded again from url (webread as raw bytes, so text files are not
%   re-encoded, and with Accept-Encoding: identity, because webread does not unpack a
%   gzip-compressed binary reply). If the download does not match either, the run stops
%   with an error, so a changed or broken source never reaches a picture.
folder = fileparts(file);
if ~isempty(folder) && ~isfolder(folder)
    mkdir(folder);
end
if file_matches(file, bytes, hashName, hashValue)
    return
end
fprintf('downloading %s\n', url);
options = weboptions('Timeout', 180, 'ContentType', 'binary', ...
    'HeaderFields', {'Accept-Encoding', 'identity'});
data = webread(url, options);
fid = fopen(file, 'w');
if fid < 0
    error('quadwind:report:resource', 'cannot write %s', file);
end
fwrite(fid, data, 'uint8');
fclose(fid);
if ~file_matches(file, bytes, hashName, hashValue)
    d = dir(file);
    error('quadwind:report:resource', ['%s does not match its recorded size (%d bytes) ', ...
        'and %s; got %d bytes'], url, bytes, hashName, d.bytes);
end
end

function ok = file_matches(file, bytes, hashName, hashValue)
%FILE_MATCHES  True when the file exists with the recorded size and hash.
ok = false;
if ~isfile(file)
    return
end
d = dir(file);
if d.bytes ~= bytes
    return
end
ok = strcmpi(quadwind.util.digest_file(file, hashName), hashValue);
end
