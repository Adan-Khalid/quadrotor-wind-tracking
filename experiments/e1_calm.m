function T = e1_calm(outDir, C, payload)
%E1_CALM  All three controllers on the figure of eight in still air (experiment E1).
%   T = e1_calm(outDir, C, payload) flies the rule-based designs with no wind at all,
%   writes outDir/calm/summary.csv (one row per controller) and outDir/calm/paths.png, and
%   returns the table. This is the weak case for the MPC: with no motor at a limit it
%   should fly like the LQR, at a higher compute cost.
F = flight_setup(C, payload);
folder = fullfile(outDir, 'calm');
if ~isfolder(folder)
    mkdir(folder);
end
rows = cell(3, 11);
logs = cell(1, 3);
for i = 1:3
    c = F.ctrls{i};
    logs{i} = quadwind.sim.fly(c, F.V, F.R, [], 'substeps', F.substeps, 'steps', F.steps);
    s = quadwind.metrics.score(logs{i}, F.scoreFrom, F.gustWindow);
    rows(i, :) = {c.name, payload, s.rmse, s.maxError, s.satShare, ...
        s.computeMedian * 1e6, s.computeP99 * 1e6, s.qpShare, s.peakShare, s.diverged, ...
        logs{i}.steps};
    fprintf('calm  %-4s rmse %.4f m  max %.4f m  sat %.3f  compute %.1f us\n', c.name, ...
        s.rmse, s.maxError, s.satShare, s.computeMedian * 1e6);
end
T = cell2table(rows, 'VariableNames', {'controller', 'payload_kg', 'rmse_m', 'max_error_m', ...
    'sat_share', 'compute_median_us', 'compute_p99_us', 'qp_share', 'peak_motor_share', ...
    'diverged', 'steps'});
writetable(T, fullfile(folder, 'summary.csv'));
quadwind.report.plot_flights(logs, fullfile(folder, 'paths.png'), ...
    sprintf('Still air, payload %.1f kg', payload), [], F.V.fMax);
end
