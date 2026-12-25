function T = group_means(done, groupVars)
%GROUP_MEANS  Mean scores per group of flights, over the flights that stayed on the path.
%   T = group_means(done, groupVars) groups the per-flight table done by the variables in
%   groupVars (cell of names). A flight that left the path is counted in 'diverged' and
%   left out of every mean, so the means are over completed flights only
%   (docs/DECISIONS.md D11). Columns: seeds (flights flown), diverged, the mean RMSE, worst
%   gust deviation, share of time at a motor limit and share of time clipped, the largest
%   peak motor share, the mean quadprog share, the number of quadprog failures, the median
%   of the per-flight median compute time and the largest 99th percentile.
keys = unique(done(:, groupVars));
rows = cell(height(keys), 11);
for i = 1:height(keys)
    sel = true(height(done), 1);
    for v = groupVars
        col = done.(v{1});
        if iscell(col)
            sel = sel & strcmp(col, keys.(v{1}){i});
        else
            sel = sel & abs(col - keys.(v{1})(i)) < 1e-9;
        end
    end
    d = done(sel, :);
    ok = d(~d.diverged, :);
    rows(i, :) = {height(d), sum(d.diverged), mean(ok.rmse_m), mean(ok.worst_gust_m), ...
        mean(ok.sat_share), mean(ok.clip_share), max(ok.peak_motor_share), ...
        mean(ok.qp_share), sum(d.qp_failures), median(d.compute_median_us), ...
        max(d.compute_p99_us)};
end
T = [keys, cell2table(rows, 'VariableNames', {'seeds', 'diverged', 'mean_rmse_m', ...
    'mean_worst_gust_m', 'mean_sat_share', 'mean_clip_share', 'max_peak_motor_share', ...
    'mean_qp_share', 'qp_failures', 'median_compute_us', 'max_compute_p99_us'})];
end
