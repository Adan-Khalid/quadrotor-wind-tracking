function C = config()
%CONFIG  All configuration files of the repository in one struct.
%   C = quadwind.util.config() returns C.vehicle, C.wind, C.trajectory, C.control and
%   C.experiments, read from config/*.json.
root = quadwind.util.repo_root();
names = {'vehicle', 'wind', 'trajectory', 'control', 'experiments'};
for i = 1:numel(names)
    C.(names{i}) = quadwind.util.read_json(fullfile(root, 'config', [names{i}, '.json']));
end
end
