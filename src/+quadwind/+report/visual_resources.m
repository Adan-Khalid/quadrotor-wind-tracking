function R = visual_resources(V, folder)
%VISUAL_RESOURCES  Download and check the third-party files the README pictures start from.
%   R = quadwind.report.visual_resources(V, folder) fetches into folder every file listed in
%   V (config/visuals.json): the PX4 x500 simulator model (model.sdf, its meshes and
%   texture), the ground photo and the hilltop photo, each checked against its recorded
%   size and hash with quadwind.report.fetch_resource. R has x500 (the model folder),
%   ground and sky (the two photo files). None of these files is kept in the repository.
x = V.x500;
R.x500 = fullfile(folder, 'x500_base');
for i = 1:numel(x.files)
    f = x.files(i);
    quadwind.report.fetch_resource([x.base_url, f.path], fullfile(R.x500, f.path), f.bytes, ...
        'git_blob_sha1', f.git_blob_sha1);
end
R.ground = photo(V.ground, folder);
R.sky = photo(V.sky, folder);
end

function file = photo(P, folder)
%PHOTO  One photo file, named after the last part of its address.
[~, name, ext] = fileparts(P.url);
file = quadwind.report.fetch_resource(P.url, fullfile(folder, [name, ext]), P.bytes, 'md5', ...
    P.md5);
end
