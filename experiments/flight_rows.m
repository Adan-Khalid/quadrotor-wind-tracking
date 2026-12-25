function out = flight_rows(action, varargin)
%FLIGHT_ROWS  Resumable per-flight results: one CSV row per flight, written as it is flown.
%   done = flight_rows('load', file)            table of earlier rows, or [] if none
%   tf = flight_rows('has', done, key)          a row matches every field of struct key
%   done = flight_rows('add', done, row, file)  append struct row, rewrite the CSV and copy
%                                               it to the checkpoint folder
switch action
    case 'load'
        file = varargin{1};
        out = [];
        if isfile(file)
            out = readtable(file, 'TextType', 'char');
        end
    case 'has'
        [done, key] = varargin{:};
        out = false;
        if isempty(done)
            return
        end
        match = true(height(done), 1);
        for name = fieldnames(key)'
            v = key.(name{1});
            if ischar(v)
                match = match & strcmp(done.(name{1}), v);
            else
                match = match & abs(done.(name{1}) - v) < 1e-9;
            end
        end
        out = any(match);
    case 'add'
        [done, row, file] = varargin{:};
        t = cell2table(struct2cell(row)', 'VariableNames', fieldnames(row)');
        if isempty(done)
            out = t;
        else
            out = [done; t];
        end
        writetable(out, file);
        root = quadwind.util.repo_root();
        if startsWith(file, root)
            quadwind.util.checkpoint(file(numel(root) + 2:end));
        end
    otherwise
        error('flight_rows:action', 'unknown action %s', action);
end
end
