function T = e7_tuning(outDir, C, payload, nEval, tuneSeeds, scoreSeeds)
%E7_TUNING  Equal-budget tuning of all three controllers, then scoring on unseen seeds (E7).
%   T = e7_tuning(outDir, C, payload, nEval, tuneSeeds, scoreSeeds) gives each controller
%   the same nEval evaluations of the same two-knob search (apply_scales): the first
%   candidate is the rule-based design (no scaling), the others are the same random
%   points for every controller, uniform in log2 scale over
%   C.experiments.tuning.log2_scale_range. Each evaluation flies the headline stress case
%   through the headline gust on every tuning seed; the cost is the mean of RMSE plus
%   worst gust deviation (a flight that leaves the path costs 1000). The best candidate
%   of each controller is then flown on scoreSeeds. Writes outDir/tuning/evals.csv
%   (resumable), best.csv, flights.csv (resumable), summary.csv, pairs.csv and
%   against_rule_mpc.csv (each tuned design minus the rule-based MPC, same seeds).
folder = fullfile(outDir, 'tuning');
if ~isfolder(folder)
    mkdir(folder);
end
E = C.experiments.tuning;
F = stress_setup(C, payload);
amp = C.wind.gust.headline_amplitude_m_per_s;
h = 1 / (C.control.control_rate_hz * F.substeps);
names = {'pid', 'lqr', 'mpc'};
stream = RandStream('mt19937ar', 'Seed', E.candidate_seed);
lo = E.log2_scale_range(1);
hi = E.log2_scale_range(2);
cand = [0, 0; lo + (hi - lo) * rand(stream, max(nEval - 1, 0), 2)];
cand = cand(1:nEval, :);

evalFile = fullfile(folder, 'evals.csv');
evals = flight_rows('load', evalFile);
Wt = cell(numel(tuneSeeds), 1);
for i = 1:numel(names)
    for e = 1:nEval
        key = struct('controller', names{i}, 'evaluation', e);
        if flight_rows('has', evals, key)
            continue
        end
        cfg = apply_scales(C.control, names{i}, cand(e, 1), cand(e, 2));
        c = quadwind.ctrl.make(names{i}, F.V, cfg);
        cost = zeros(numel(tuneSeeds), 1);
        nDiv = 0;
        for j = 1:numel(tuneSeeds)
            if isempty(Wt{j})
                Wt{j} = quadwind.wind.make(C.wind, amp, tuneSeeds(j), F.tEnd + 1, h);
            end
            log = quadwind.sim.fly(c, F.V, F.R, Wt{j}, 'substeps', F.substeps, ...
                'steps', F.steps);
            s = quadwind.metrics.score(log, F.scoreFrom, F.gustWindow);
            if s.diverged
                cost(j) = 1000;
                nDiv = nDiv + 1;
            else
                cost(j) = s.rmse + s.worstGust;
            end
        end
        row = key;
        row.log2_a = cand(e, 1);
        row.log2_b = cand(e, 2);
        row.cost_m = mean(cost);
        row.diverged = nDiv;
        evals = flight_rows('add', evals, row, evalFile);
        fprintf('tuning %-4s eval %2d  a %+.2f b %+.2f  cost %.4f\n', names{i}, e, ...
            cand(e, 1), cand(e, 2), row.cost_m);
    end
end

best = cell(numel(names), 5);
for i = 1:numel(names)
    d = evals(strcmp(evals.controller, names{i}) & evals.evaluation <= nEval, :);
    [~, k] = min(d.cost_m);
    rule = d.cost_m(d.evaluation == 1);
    best(i, :) = {names{i}, d.evaluation(k), d.log2_a(k), d.log2_b(k), ...
        d.cost_m(k) / rule};
end
B = cell2table(best, 'VariableNames', {'controller', 'best_evaluation', 'log2_a', ...
    'log2_b', 'cost_relative_to_rule_based'});
writetable(B, fullfile(folder, 'best.csv'));

file = fullfile(folder, 'flights.csv');
done = flight_rows('load', file);
for seed = scoreSeeds(:)'
    W = [];
    for i = 1:numel(names)
        key = struct('controller', names{i}, 'seed', seed);
        if flight_rows('has', done, key)
            continue
        end
        if isempty(W)
            W = quadwind.wind.make(C.wind, amp, seed, F.tEnd + 1, h);
        end
        cfg = apply_scales(C.control, names{i}, B.log2_a(i), B.log2_b(i));
        c = quadwind.ctrl.make(names{i}, F.V, cfg);
        log = quadwind.sim.fly(c, F.V, F.R, W, 'substeps', F.substeps, 'steps', F.steps);
        row = score_row(key, log, F);
        done = flight_rows('add', done, row, file);
        fprintf('tuned seed %4d %-4s rmse %.4f worst %.4f sat %.3f\n', seed, names{i}, ...
            row.rmse_m, row.worst_gust_m, row.sat_share);
    end
end
T = group_means(done, {'controller'});
writetable(T, fullfile(folder, 'summary.csv'));
done.scenario = repmat({'tuned'}, height(done), 1);
P = paired_table(done, 'scenario', 'controller', C.experiments.bootstrap.pairs, ...
    {'rmse_m', 'worst_gust_m', 'sat_share'}, C.experiments.bootstrap);
writetable(P, fullfile(folder, 'pairs.csv'));
against_rule_mpc(outDir, C, done, strcat(done.controller, {' tuned'}), ...
    fullfile(folder, 'against_rule_mpc.csv'));
end
