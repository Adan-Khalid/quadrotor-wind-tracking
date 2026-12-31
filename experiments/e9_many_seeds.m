function T = e9_many_seeds(outDir, C, payload, seeds)
%E9_MANY_SEEDS  How often does a rule-based design lose the path in the fast-lap case? (E9)
%   T = e9_many_seeds(outDir, C, payload, seeds) flies the rule-based designs (PID and LQR
%   each with plain clipping and with prioritised desaturation, and the MPC) through the
%   headline stress case and the headline gust on a new block of turbulence seeds, much
%   larger than the scoring block, because an event that happens once in a hundred
%   flights is easily missed by 30. It counts the flights whose 3D position error
%   passed C.experiments.many_seeds.large_error_m and those that left the path, each as a
%   share with a 95 % Wilson interval. The scores of the other experiments do not use
%   these flights. Writes outDir/many_seeds/flights.csv (resumable) and summary.csv.
folder = fullfile(outDir, 'many_seeds');
if ~isfolder(folder)
    mkdir(folder);
end
file = fullfile(folder, 'flights.csv');
done = flight_rows('load', file);
limit = C.experiments.many_seeds.large_error_m;
F = stress_setup(C, payload);
designs = {'pid', 'clip'; 'pid', 'desat'; 'lqr', 'clip'; 'lqr', 'desat'; 'mpc', 'clip'};
amp = C.wind.gust.headline_amplitude_m_per_s;
for seed = seeds(:)'
    W = [];
    for i = 1:size(designs, 1)
        c = F.ctrls{cellfun(@(x) strcmp(x.name, designs{i, 1}), F.ctrls)};
        key = struct('controller', c.name, 'allocation', designs{i, 2}, 'seed', seed);
        if flight_rows('has', done, key)
            continue
        end
        if isempty(W)
            W = quadwind.wind.make(C.wind, amp, seed, F.tEnd + 1, ...
                1 / (C.control.control_rate_hz * F.substeps));
        end
        log = quadwind.sim.fly(c, F.V, F.R, W, 'substeps', F.substeps, 'steps', F.steps, ...
            'desaturate', strcmp(designs{i, 2}, 'desat'));
        row = score_row(key, log, F);
        done = flight_rows('add', done, row, file);
        if row.diverged || row.max_error_m > limit
            fprintf('many seeds %4d %-4s %-5s largest error %.2f m, left the path: %d\n', ...
                seed, c.name, designs{i, 2}, row.max_error_m, row.diverged);
        end
    end
end
rows = cell(size(designs, 1), 13);
for i = 1:size(designs, 1)
    d = done(strcmp(done.controller, designs{i, 1}) & ...
        strcmp(done.allocation, designs{i, 2}), :);
    n = height(d);
    large = sum(d.max_error_m > limit | d.diverged);
    left = sum(d.diverged);
    [lo, hi] = quadwind.metrics.share_ci(large, n);
    [loLeft, hiLeft] = quadwind.metrics.share_ci(left, n);
    kept = d.worst_gust_m(~d.diverged);
    rows(i, :) = {designs{i, 1}, designs{i, 2}, n, large, large / n, lo, hi, left, ...
        loLeft, hiLeft, median(d.worst_gust_m, 'omitnan'), mean(kept), limit};
    fprintf('many seeds %-4s %-5s %d of %d flights passed %.1f m, %d left the path\n', ...
        designs{i, :}, large, n, limit, left);
end
T = cell2table(rows, 'VariableNames', {'controller', 'allocation', 'seeds', ...
    'large_error_flights', 'large_error_share', 'share_ci95_low', 'share_ci95_high', ...
    'left_path_flights', 'left_ci95_low', 'left_ci95_high', 'median_worst_gust_m', ...
    'mean_worst_gust_m_flights_on_path', 'large_error_m'});
writetable(T, fullfile(folder, 'summary.csv'));
end
