function T = e3_stress(outDir, C, payload, shares, seeds)
%E3_STRESS  The three controllers through the headline gust on faster laps (stress case).
%   T = e3_stress(outDir, C, payload, shares, seeds) finds, for each target share in
%   shares, the lap period at which the still-air feedforward needs that share of the
%   motor limit (quadwind.traj.period_for_share, docs/DECISIONS.md D15), then flies every
%   controller through the headline gust for every turbulence seed. At the headline share
%   it also flies every seed with no gust (same mean wind and turbulence), which separates
%   the error the gust adds from the error the fast path causes by itself. The flight
%   length and gust timing stay those of the normal flight. Outputs in outDir/stress/:
%     flights.csv           one row per flight, written as it is flown (resumable)
%     periods.csv           each share's lap period, achieved share and peak tilt
%     summary.csv           means per share, gust and controller (group_means)
%     pairs.csv             paired differences between controllers, headline gust
%     gust_effect.csv       per controller: with the gust minus without, paired by seed
%     gust_added_pairs.csv  the error the gust adds, compared between controllers
%     example_flight.png    the first seed at the headline share and gust
folder = fullfile(outDir, 'stress');
if ~isfolder(folder)
    mkdir(folder);
end
S = C.trajectory.stress;
amp = C.wind.gust.headline_amplitude_m_per_s;
B = C.experiments.bootstrap;
Ts = 1 / C.control.control_rate_hz;
tEnd = C.trajectory.ramp_s + C.trajectory.laps * C.trajectory.period_s;
V = quadwind.vehicle.params(C.vehicle, payload);
n = numel(shares);
periods = zeros(n, 1);
achieved = zeros(n, 1);
tilt = zeros(n, 1);
setups = cell(n, 1);
for j = 1:n
    [periods(j), achieved(j)] = quadwind.traj.period_for_share(C.trajectory, V, shares(j), ...
        Ts, tEnd);
    Cs = C;
    Cs.trajectory.period_s = periods(j);
    setups{j} = flight_setup(Cs, payload, tEnd);
    tv = setups{j}.R.tvec(:, 1:setups{j}.steps);
    tilt(j) = max(atan2d(vecnorm(tv(1:2, :)), tv(3, :)));
    fprintf('stress share %.2f -> period %.3f s (achieved %.4f, peak tilt %.1f deg)\n', ...
        shares(j), periods(j), achieved(j), tilt(j));
end
writetable(table(shares(:), periods, achieved, tilt, 'VariableNames', {'target_share', ...
    'period_s', 'achieved_share', 'peak_tilt_deg'}), fullfile(folder, 'periods.csv'));

file = fullfile(folder, 'flights.csv');
done = flight_rows('load', file);
exampleLogs = cell(1, 3);
for j = 1:n
    F = setups{j};
    isHeadline = abs(shares(j) - S.headline_share) < 1e-9;
    gusts = amp;
    if isHeadline
        gusts = [amp, 0];
    end
    for gust = gusts
        for seed = seeds(:)'
            W = quadwind.wind.make(C.wind, gust, seed, F.tEnd + 1, Ts / F.substeps);
            for i = 1:3
                c = F.ctrls{i};
                key = struct('controller', c.name, 'target_share', shares(j), ...
                    'gust_m_per_s', gust, 'seed', seed);
                isDone = flight_rows('has', done, key);
                wantExample = isHeadline && gust == amp && seed == seeds(1);
                if isDone && ~wantExample
                    continue
                end
                log = quadwind.sim.fly(c, F.V, F.R, W, 'substeps', F.substeps, ...
                    'steps', F.steps);
                if wantExample
                    exampleLogs{i} = log;
                end
                if isDone
                    continue
                end
                key.period_s = periods(j);
                key.payload_kg = payload;
                row = score_row(key, log, F);
                done = flight_rows('add', done, row, file);
                fprintf('stress %.2f gust %4.1f seed %4d %-4s rmse %.4f worst %.4f sat %.3f\n', ...
                    shares(j), gust, seed, c.name, row.rmse_m, row.worst_gust_m, row.sat_share);
            end
        end
    end
end
T = group_means(done, {'target_share', 'gust_m_per_s', 'controller'});
T.period_s = arrayfun(@(s) period_of(s, shares, periods), T.target_share);
writetable(T, fullfile(folder, 'summary.csv'));
G = done(done.gust_m_per_s == amp, :);
P = paired_table(G, 'target_share', 'controller', B.pairs, ...
    {'rmse_m', 'worst_gust_m', 'sat_share'}, B);
writetable(P, fullfile(folder, 'pairs.csv'));
H = done(abs(done.target_share - S.headline_share) < 1e-9, :);
if any(H.gust_m_per_s == 0)
    H.gust_case = repmat({'no_gust'}, height(H), 1);
    H.gust_case(H.gust_m_per_s == amp) = {'gust'};
    E = paired_table(H, 'controller', 'gust_case', {{'gust', 'no_gust'}}, ...
        {'rmse_m', 'worst_gust_m', 'sat_share'}, B);
    writetable(E, fullfile(folder, 'gust_effect.csv'));
    A = gust_added(H);
    writetable(paired_table(A, 'target_share', 'controller', B.pairs, ...
        {'added_worst_gust_m', 'added_rmse_m'}, B), fullfile(folder, 'gust_added_pairs.csv'));
end
if all(~cellfun(@isempty, exampleLogs))
    j = find(abs(shares - S.headline_share) < 1e-9, 1);
    quadwind.report.plot_flights(exampleLogs, fullfile(folder, 'example_flight.png'), ...
        sprintf(['Fast laps, %.1f s per lap (the path alone needs %.0f %% of the motor ', ...
        'limit), %g m/s gust, turbulence seed %d'], periods(j), 100 * shares(j), amp, ...
        seeds(1)), [C.wind.gust.start_s, ...
        C.wind.gust.start_s + C.wind.gust.rise_s + C.wind.gust.hold_s + C.wind.gust.fall_s], ...
        V.fMax);
end
end

function p = period_of(share, shares, periods)
%PERIOD_OF  Lap period of one target share (NaN if the share was not flown in this call).
k = find(abs(shares - share) < 1e-9, 1);
p = NaN;
if ~isempty(k)
    p = periods(k);
end
end

function A = gust_added(H)
%GUST_ADDED  Per controller and seed: the error with the gust minus the error without it.
%   Seeds where either flight left the path are left out.
keys = unique(H(:, {'controller', 'seed'}));
rows = cell(0, 5);
for i = 1:height(keys)
    sel = strcmp(H.controller, keys.controller{i}) & H.seed == keys.seed(i) & ~H.diverged;
    withGust = H(sel & H.gust_m_per_s > 0, :);
    without = H(sel & H.gust_m_per_s == 0, :);
    if height(withGust) == 1 && height(without) == 1
        rows(end + 1, :) = {H.target_share(1), keys.controller{i}, keys.seed(i), ...
            withGust.worst_gust_m - without.worst_gust_m, ...
            withGust.rmse_m - without.rmse_m}; %#ok<AGROW>
    end
end
A = cell2table(rows, 'VariableNames', {'target_share', 'controller', 'seed', ...
    'added_worst_gust_m', 'added_rmse_m'});
A.diverged = false(height(A), 1);
end
