function kept = keep_flights(folder, stampFile, flightHash, forced, saved)
%KEEP_FLIGHTS  Reuse saved flights only when the same code flew them.
%   kept = quadwind.util.keep_flights(folder, stampFile, flightHash, forced, saved) is called
%   before an experiment flies. The per-flight tables in folder (flights.csv, and evals.csv
%   of the tuning) let an interrupted run go on where it stopped. They are kept when
%   stampFile names the same flightHash (quadwind.util.code_hash, scope 'flights') and
%   forced is false. Otherwise they are deleted, so every flight is flown again, and the
%   stamp is written anew. The stamp is not part of the repository: a fresh copy has none,
%   so its first full run flies everything instead of reading back the published tables.
%   saved is this folder's copy in the checkpoint folder, or '' without one: a table that
%   the checkpoint does not hold was not flown by this run and is deleted as well.
kept = false;
if isfile(stampFile) && ~forced
    s = quadwind.util.read_json(stampFile);
    kept = isfield(s, 'flight_hash') && strcmp(s.flight_hash, flightHash);
end
for name = {'flights.csv', 'evals.csv'}
    file = fullfile(folder, name{1});
    ours = kept && (isempty(saved) || isfile(fullfile(saved, name{1})));
    if isfile(file) && ~ours
        delete(file);
    end
end
if kept
    return
end
if ~isfolder(fileparts(stampFile))
    mkdir(fileparts(stampFile));
end
fid = fopen(stampFile, 'w');
if fid < 0
    error('quadwind:util:noFile', 'cannot write %s', stampFile);
end
fprintf(fid, '%s', jsonencode(struct('flight_hash', flightHash)));
fclose(fid);
end
