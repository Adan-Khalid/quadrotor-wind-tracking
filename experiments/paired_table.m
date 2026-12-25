function P = paired_table(done, groupVar, labelVar, pairs, metrics, B)
%PAIRED_TABLE  Paired differences per seed with 95 % bootstrap intervals (DECISIONS D12).
%   P = paired_table(done, groupVar, labelVar, pairs, metrics, B) takes a per-flight table
%   with a 'seed' column. Within each value of groupVar (for example the gust amplitude)
%   and for each pair {a, b} of labelVar values (for example {'mpc', 'lqr'}), it matches
%   the flights of a and b on the seed and reports, for each metric, the mean of
%   (a - b), its 95 % percentile bootstrap interval over seeds (B.resamples resamples,
%   stream seed B.seed) and the number of seeds used. A seed on which either flight left
%   the path is dropped from that pair, so 'seeds' can be smaller than the seeds flown.
%   A negative mean_diff on an error metric means a did better.
groups = unique(done.(groupVar));
if ~iscell(groups)
    groups = num2cell(groups);
end
if ~iscell(pairs{1})
    pairs = num2cell(pairs, 2);
end
rows = cell(0, 8);
for gi = 1:numel(groups)
    g = groups{gi};
    if ischar(g)
        inGroup = strcmp(done.(groupVar), g);
    else
        inGroup = abs(done.(groupVar) - g) < 1e-9;
    end
    for k = 1:numel(pairs)
        a = pairs{k}{1};
        b = pairs{k}{2};
        A = done(inGroup & strcmp(done.(labelVar), a) & ~done.diverged, :);
        Bt = done(inGroup & strcmp(done.(labelVar), b) & ~done.diverged, :);
        [~, ia, ib] = intersect(A.seed, Bt.seed);
        if isempty(ia)
            continue
        end
        for mi = 1:numel(metrics)
            d = A.(metrics{mi})(ia) - Bt.(metrics{mi})(ib);
            [m, lo, hi, used] = quadwind.metrics.paired_ci(d, B.resamples, B.seed);
            rows(end + 1, :) = {string(g), a, b, metrics{mi}, used, m, lo, hi}; %#ok<AGROW>
        end
    end
end
P = cell2table(rows, 'VariableNames', {groupVar, 'a', 'b', 'metric', 'seeds', ...
    'mean_diff_a_minus_b', 'ci95_low', 'ci95_high'});
end
