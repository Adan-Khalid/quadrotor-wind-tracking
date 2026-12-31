function T = e11_gust_timing(outDir, C, payload, seeds)
%E11_GUST_TIMING  The headline case with the gust at other moments and from other sides (E11).
%   T = e11_gust_timing(outDir, C, payload, seeds) flies the rule-based designs (PID and
%   LQR each with plain clipping and with prioritised desaturation, and the MPC) and the
%   designs tuned in E7 (outDir/tuning/best.csv, not tuned again) through the headline
%   stress case and gust, with the gust's start spread evenly over one lap (one start per
%   seed) and the gust towards each of C.experiments.gust_timing's directions. The other
%   experiments use one start and one direction, so their intervals only cover the
%   turbulence; this asks how much the result owes to that choice. Each flight is scored
%   from its own gust start to 3 s after its gust's end. Writes outDir/gust_timing/
%   flights.csv (resumable), summary.csv (means per direction) and pairs.csv (paired
%   differences per direction, and over all directions with each seed's directions
%   averaged first).
folder = fullfile(outDir, 'gust_timing');
if ~isfolder(folder)
    mkdir(folder);
end
file = fullfile(folder, 'flights.csv');
done = flight_rows('load', file);
F = stress_setup(C, payload);
G = C.wind.gust;
gustLength = G.rise_s + G.hold_s + G.fall_s + 3;
firstStart = F.tEnd - gustLength - F.period;
designs = [struct('name', {'pid clip', 'pid desat', 'lqr clip', 'lqr desat', 'mpc'}, ...
    'ctrl', F.ctrls([1, 1, 2, 2, 3]), 'desat', {false, true, false, true, false}), ...
    tuned_designs(outDir, C, F.V)];
for j = 1:numel(seeds)
    start = firstStart + F.period * (j - 0.5) / numel(seeds);
    W = [];
    for toward = C.experiments.gust_timing.toward_deg_from_east(:)'
        for d = designs
            key = struct('design', d.name, 'toward_deg', toward, 'seed', seeds(j));
            if flight_rows('has', done, key)
                continue
            end
            if isempty(W)
                W = quadwind.wind.make(C.wind, G.headline_amplitude_m_per_s, seeds(j), ...
                    F.tEnd + 1, 1 / (C.control.control_rate_hz * F.substeps));
            end
            W.gust.start_s = start;
            W.gustDir = [cosd(toward); sind(toward); 0];
            F.gustWindow = start + [0, gustLength];
            log = quadwind.sim.fly(d.ctrl, F.V, F.R, W, 'substeps', F.substeps, ...
                'steps', F.steps, 'desaturate', d.desat);
            key.start_s = start;
            row = score_row(key, log, F);
            done = flight_rows('add', done, row, file);
        end
    end
    fprintf('gust timing seed %4d start %.2f s done\n', seeds(j), start);
end
T = group_means(done, {'toward_deg', 'design'});
writetable(T, fullfile(folder, 'summary.csv'));
metrics = {'rmse_m', 'worst_gust_m'};
done.wind = arrayfun(@(d) sprintf('towards %g deg', d), done.toward_deg, ...
    'UniformOutput', false);
cols = [{'wind', 'design', 'seed', 'diverged'}, metrics];
both = [done(:, cols); over_directions(done, cols, metrics)];
P = paired_table(both, 'wind', 'design', {{'mpc', 'lqr clip'}, {'mpc', 'lqr desat'}, ...
    {'mpc', 'pid clip'}, {'mpc', 'pid desat'}, {'mpc tuned', 'lqr tuned'}, ...
    {'mpc tuned', 'lqr tuned desat'}, {'mpc tuned', 'pid tuned'}}, ...
    metrics, C.experiments.bootstrap);
writetable(P, fullfile(folder, 'pairs.csv'));
end

function D = tuned_designs(outDir, C, V)
%TUNED_DESIGNS  The three designs E7 found on the tuning seeds, with plain clipping, and
%   the tuned LQR with prioritised desaturation as well.
B = readtable(fullfile(outDir, 'tuning', 'best.csv'), 'TextType', 'char');
D = struct('name', {}, 'ctrl', {}, 'desat', {});
for i = 1:height(B)
    name = B.controller{i};
    cfg = apply_scales(C.control, name, B.log2_a(i), B.log2_b(i));
    D(i) = struct('name', [name, ' tuned'], 'ctrl', quadwind.ctrl.make(name, V, cfg), ...
        'desat', false);
end
better = D(strcmp({D.name}, 'lqr tuned'));
better.name = 'lqr tuned desat';
better.desat = true;
D = [D, better];
end

function A = over_directions(done, cols, metrics)
%OVER_DIRECTIONS  One row per design and seed: its metrics averaged over the directions.
%   A seed counts as diverged if the design left the path in any direction.
[g, design, seed] = findgroups(done.design, done.seed);
A = table(design, seed, 'VariableNames', {'design', 'seed'});
A.wind = repmat({'all directions'}, height(A), 1);
A.diverged = splitapply(@(x) double(any(x)), done.diverged, g);
for m = metrics
    A.(m{1}) = splitapply(@mean, done.(m{1}), g);
end
A = A(:, cols);
end
