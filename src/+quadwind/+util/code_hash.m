function h = code_hash(root, scope)
%CODE_HASH  SHA-256 over the files that decide a result, as 64 lowercase hex characters.
%   h = quadwind.util.code_hash(root, 'all') covers every MATLAB file and configuration of
%   the repository: run_all skips a finished step only while this hash is unchanged.
%   h = quadwind.util.code_hash(root, 'flights') leaves out what cannot change a flight:
%   the drawing code (src/+quadwind/+report, make_figures.m, make_readme_assets.m), its
%   settings (config/visuals.json), the tests and run_all.m. Saved flights are reused
%   only while this second hash is unchanged (quadwind.util.keep_flights).
files = [dir(fullfile(root, 'src', '**', '*.m')); dir(fullfile(root, 'experiments', '*.m')); ...
    dir(fullfile(root, 'design', '*.m')); dir(fullfile(root, 'config', '*.json'))];
names = arrayfun(@(f) strrep(fullfile(f.folder, f.name), '\', '/'), files, ...
    'UniformOutput', false);
names = cellfun(@(f) f(numel(root) + 2:end), names, 'UniformOutput', false);
switch scope
    case 'all'
        tests = dir(fullfile(root, 'tests', '*.m'));
        names = [names(:); cellstr(strcat('tests/', {tests.name}')); {'run_all.m'}];
    case 'flights'
        drawing = contains(names, '/+report/') | endsWith(names, {'/make_figures.m', ...
            '/make_readme_assets.m', '/visuals.json'});
        names = names(~drawing);
    otherwise
        error('quadwind:util:scope', 'unknown scope %s', scope);
end
names = sort(names(:));
parts = cellfun(@(f) [f, ':', quadwind.util.sha256_file(fullfile(root, f))], names, ...
    'UniformOutput', false);
h = quadwind.util.sha256_bytes(uint8(strjoin(parts, newline)));
end
