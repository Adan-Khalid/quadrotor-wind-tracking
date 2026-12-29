function C = config()
%CONFIG  All configuration files of the repository in one struct.
%   C = quadwind.util.config() returns C.vehicle, C.wind, C.trajectory, C.control,
%   C.experiments and C.visuals, read from config/*.json.
root = quadwind.util.repo_root();
names = {'vehicle', 'wind', 'trajectory', 'control', 'experiments', 'visuals'};
for i = 1:numel(names)
    C.(names{i}) = quadwind.util.read_json(fullfile(root, 'config', [names{i}, '.json']));
end
end
