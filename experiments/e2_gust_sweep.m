function T = e2_gust_sweep(outDir, C, payload, amplitudes, seeds)
%E2_GUST_SWEEP  The three controllers through the same gust at several strengths (E2).
%   T = e2_gust_sweep(outDir, C, payload, amplitudes, seeds) flies every controller for
%   every gust amplitude (m/s) and turbulence seed, all through the same mean wind,
%   turbulence and gust for a given seed. One row per flight goes to
%   outDir/gust_sweep/flights.csv as soon as it is flown, so an interrupted run resumes
%   where it stopped. Then outDir/gust_sweep/summary.csv gets the means per amplitude and
%   controller (group_means), pairs.csv the paired differences between controllers, and
%   the first seed at the headline amplitude is drawn in example_flight.png.
F = flight_setup(C, payload);
folder = fullfile(outDir, 'gust_sweep');
if ~isfolder(folder)
    mkdir(folder);
end
file = fullfile(folder, 'flights.csv');
done = flight_rows('load', file);
headline = C.wind.gust.headline_amplitude_m_per_s;
exampleLogs = cell(1, 3);
for amp = amplitudes(:)'
    for seed = seeds(:)'
        W = quadwind.wind.make(C.wind, amp, seed, F.tEnd + 1, ...
            1 / (C.control.control_rate_hz * F.substeps));
        for i = 1:3
            c = F.ctrls{i};
            key = struct('controller', c.name, 'amplitude_m_per_s', amp, 'seed', seed);
            isDone = flight_rows('has', done, key);
            wantExample = amp == headline && seed == seeds(1);
            if isDone && ~wantExample
                continue
            end
            log = quadwind.sim.fly(c, F.V, F.R, W, 'substeps', F.substeps, 'steps', F.steps);
            if wantExample
                exampleLogs{i} = log;
            end
            if isDone
                continue
            end
            key.payload_kg = payload;
            row = score_row(key, log, F);
            done = flight_rows('add', done, row, file);
            fprintf('gust %4.1f seed %4d %-4s rmse %.4f worst %.4f sat %.3f\n', amp, seed, ...
                c.name, row.rmse_m, row.worst_gust_m, row.sat_share);
        end
    end
end
T = group_means(done, {'amplitude_m_per_s', 'controller'});
writetable(T, fullfile(folder, 'summary.csv'));
P = paired_table(done, 'amplitude_m_per_s', 'controller', C.experiments.bootstrap.pairs, ...
    {'rmse_m', 'worst_gust_m', 'sat_share'}, C.experiments.bootstrap);
writetable(P, fullfile(folder, 'pairs.csv'));
if all(~cellfun(@isempty, exampleLogs))
    quadwind.report.plot_flights(exampleLogs, fullfile(folder, 'example_flight.png'), ...
        sprintf('Gust %g m/s, turbulence seed %d, payload %.1f kg', headline, seeds(1), ...
        payload), [C.wind.gust.start_s, F.gustWindow(2) - 3], F.V.fMax);
end
end
