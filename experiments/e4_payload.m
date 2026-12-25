function T = e4_payload(outDir, C, payloads, seeds)
%E4_PAYLOAD  Thrust margin: the three controllers at several payloads, headline gust (E4).
%   T = e4_payload(outDir, C, payloads, seeds) flies the normal figure of eight through the
%   headline gust for every payload (kg) and turbulence seed, each controller designed for
%   that payload. Writes outDir/payload/flights.csv (resumable), summary.csv and pairs.csv.
folder = fullfile(outDir, 'payload');
if ~isfolder(folder)
    mkdir(folder);
end
file = fullfile(folder, 'flights.csv');
done = flight_rows('load', file);
amp = C.wind.gust.headline_amplitude_m_per_s;
for payload = payloads(:)'
    F = flight_setup(C, payload);
    for seed = seeds(:)'
        W = [];
        for i = 1:3
            c = F.ctrls{i};
            key = struct('controller', c.name, 'payload_kg', payload, 'seed', seed);
            if flight_rows('has', done, key)
                continue
            end
            if isempty(W)
                W = quadwind.wind.make(C.wind, amp, seed, F.tEnd + 1, ...
                    1 / (C.control.control_rate_hz * F.substeps));
            end
            log = quadwind.sim.fly(c, F.V, F.R, W, 'substeps', F.substeps, 'steps', F.steps);
            row = score_row(key, log, F);
            done = flight_rows('add', done, row, file);
            fprintf('payload %.1f seed %4d %-4s rmse %.4f worst %.4f sat %.3f peak %.3f\n', ...
                payload, seed, c.name, row.rmse_m, row.worst_gust_m, row.sat_share, ...
                row.peak_motor_share);
        end
    end
end
T = group_means(done, {'payload_kg', 'controller'});
writetable(T, fullfile(folder, 'summary.csv'));
P = paired_table(done, 'payload_kg', 'controller', C.experiments.bootstrap.pairs, ...
    {'rmse_m', 'worst_gust_m', 'sat_share'}, C.experiments.bootstrap);
writetable(P, fullfile(folder, 'pairs.csv'));
end
