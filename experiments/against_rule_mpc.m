function P = against_rule_mpc(outDir, C, done, labels, file)
%AGAINST_RULE_MPC  Paired differences from the rule-based MPC on the headline stress case.
%   P = against_rule_mpc(outDir, C, done, labels, file) takes the per-flight table done of
%   another experiment on the headline stress case, with one label per row (cell of char,
%   for example 'lqr desat'), and the rule-based MPC's flights of the same case from
%   outDir/stress/flights.csv. Flights are matched on the turbulence seed, as in every
%   other comparison (paired_table), and the differences, label minus rule-based MPC, are
%   written to file. Seeds flown by only one of the two are left out.
P = [];
R = flight_rows('load', fullfile(outDir, 'stress', 'flights.csv'));
if isempty(R)
    fprintf('no stress flights, no comparison with the rule-based MPC\n');
    return
end
R = R(strcmp(R.controller, 'mpc') & ...
    abs(R.target_share - C.trajectory.stress.headline_share) < 1e-9 & ...
    R.gust_m_per_s == C.wind.gust.headline_amplitude_m_per_s, :);
metrics = {'rmse_m', 'worst_gust_m'};
cols = [{'seed', 'diverged'}, metrics];
both = [R(:, cols); done(:, cols)];
both.design = [repmat({'mpc rule-based'}, height(R), 1); labels(:)];
both.scenario = repmat({'fast laps'}, height(both), 1);
names = unique(labels(:), 'stable');
pairs = cellfun(@(a) {a, 'mpc rule-based'}, names(:)', 'UniformOutput', false);
P = paired_table(both, 'scenario', 'design', pairs, metrics, C.experiments.bootstrap);
writetable(P, file);
end
