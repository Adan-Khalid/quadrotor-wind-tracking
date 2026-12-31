function T = e5_desat(outDir, C, payload, seeds)
%E5_DESAT  Ablation: PID and LQR with plain clipping against prioritised desaturation (E5).
%   T = e5_desat(outDir, C, payload, seeds) flies the headline stress case through the
%   headline gust with PID and LQR, each once with clipping (as in every other experiment)
%   and once with quadwind.ctrl.desaturate (roll and pitch first, then thrust, then yaw).
%   This asks whether a better allocator gives PID and LQR most of what the MPC gains
%   from knowing the limits. Writes outDir/desat/flights.csv (resumable), summary.csv
%   pairs.csv (desat minus clip, per controller) and against_rule_mpc.csv (each design with
%   desaturation minus the rule-based MPC of the stress experiment, same seeds).
folder = fullfile(outDir, 'desat');
if ~isfolder(folder)
    mkdir(folder);
end
file = fullfile(folder, 'flights.csv');
done = flight_rows('load', file);
F = stress_setup(C, payload);
amp = C.wind.gust.headline_amplitude_m_per_s;
names = C.experiments.desaturation.controllers;
modes = {'clip', 'desat'};
for seed = seeds(:)'
    W = [];
    for i = 1:numel(F.ctrls)
        c = F.ctrls{i};
        if ~any(strcmp(names, c.name))
            continue
        end
        for m = 1:2
            key = struct('controller', c.name, 'allocation', modes{m}, 'seed', seed);
            if flight_rows('has', done, key)
                continue
            end
            if isempty(W)
                W = quadwind.wind.make(C.wind, amp, seed, F.tEnd + 1, ...
                    1 / (C.control.control_rate_hz * F.substeps));
            end
            log = quadwind.sim.fly(c, F.V, F.R, W, 'substeps', F.substeps, ...
                'steps', F.steps, 'desaturate', m == 2);
            row = score_row(key, log, F);
            row.period_s = F.period;
            done = flight_rows('add', done, row, file);
            fprintf('desat seed %4d %-4s %-5s rmse %.4f worst %.4f sat %.3f\n', seed, ...
                c.name, modes{m}, row.rmse_m, row.worst_gust_m, row.sat_share);
        end
    end
end
T = group_means(done, {'controller', 'allocation'});
writetable(T, fullfile(folder, 'summary.csv'));
P = paired_table(done, 'controller', 'allocation', {{'desat', 'clip'}}, ...
    {'rmse_m', 'worst_gust_m', 'sat_share'}, C.experiments.bootstrap);
writetable(P, fullfile(folder, 'pairs.csv'));
D = done(strcmp(done.allocation, 'desat'), :);
against_rule_mpc(outDir, C, D, strcat(D.controller, {' desat'}), ...
    fullfile(folder, 'against_rule_mpc.csv'));
end
