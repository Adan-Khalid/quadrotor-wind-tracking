function tf = step_marker(action, marker, saved, codeHash, mode, failed)
%STEP_MARKER  The file that says a step of run_all is finished.
%   tf = quadwind.util.step_marker('done', marker, saved, codeHash) is true when the marker
%   was written by a run of the same code and settings (codeHash).
%   quadwind.util.step_marker('clear', marker, saved) deletes the marker and its copy saved
%   in the checkpoint folder ('' without one). run_all does this before a step starts, so
%   a step that is interrupted is not taken for finished.
%   tf = quadwind.util.step_marker('write', marker, saved, codeHash, mode, failed) writes
%   the marker, unless an earlier step of this run failed (failed, a cell of step names, is
%   not empty): a later step may have read incomplete tables, so it runs again next time.
tf = false;
switch action
    case 'done'
        if isfile(marker)
            m = quadwind.util.read_json(marker);
            tf = isfield(m, 'code_hash') && strcmp(m.code_hash, codeHash);
        end
    case 'clear'
        for file = {marker, saved}
            if ~isempty(file{1}) && isfile(file{1})
                delete(file{1});
            end
        end
    case 'write'
        if ~isempty(failed)
            return
        end
        m = struct('code_hash', codeHash, 'mode', mode, 'finished', ...
            char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss')));
        fid = fopen(marker, 'w');
        if fid < 0
            error('quadwind:util:noFile', 'cannot write %s', marker);
        end
        fprintf(fid, '%s', jsonencode(m));
        fclose(fid);
        tf = true;
    otherwise
        error('quadwind:util:action', 'unknown action %s', action);
end
end
