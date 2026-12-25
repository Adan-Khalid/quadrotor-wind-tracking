function T = e6_model_error(outDir, C, payload, factors, seeds)
%E6_MODEL_ERROR  Controllers designed for the wrong mass, headline stress case (E6).
%   T = e6_model_error(outDir, C, payload, factors, seeds) designs all three controllers
%   and the feedforward for factor x the true mass (scale_mass; inertia unchanged) and
%   flies them on the true vehicle through the headline stress case and gust. A factor of
%   1 is the nominal design. Writes outDir/model_error/flights.csv (resumable),
%   summary.csv and pairs.csv (per factor).
folder = fullfile(outDir, 'model_error');
if ~isfolder(folder)
    mkdir(folder);
end
file = fullfile(folder, 'flights.csv');
done = flight_rows('load', file);
F = stress_setup(C, payload);
amp = C.wind.gust.headline_amplitude_m_per_s;
names = {'pid', 'lqr', 'mpc'};
Ts = 1 / C.control.control_rate_hz;
for factor = factors(:)'
    Vd = scale_mass(F.V, factor);
    R = quadwind.traj.reference(F.C.trajectory, Vd, F.R.t);
    ctrls = cellfun(@(n) quadwind.ctrl.make(n, Vd, C.control), names, 'UniformOutput', false);
    for seed = seeds(:)'
        W = [];
        for i = 1:3
            c = ctrls{i};
            key = struct('controller', c.name, 'mass_factor', factor, 'seed', seed);
            if flight_rows('has', done, key)
                continue
            end
            if isempty(W)
                W = quadwind.wind.make(C.wind, amp, seed, F.tEnd + 1, Ts / F.substeps);
            end
            log = quadwind.sim.fly(c, F.V, R, W, 'substeps', F.substeps, 'steps', F.steps);
            row = score_row(key, log, F);
            done = flight_rows('add', done, row, file);
            fprintf('mass x%.2f seed %4d %-4s rmse %.4f worst %.4f sat %.3f\n', factor, ...
                seed, c.name, row.rmse_m, row.worst_gust_m, row.sat_share);
        end
    end
end
T = group_means(done, {'mass_factor', 'controller'});
writetable(T, fullfile(folder, 'summary.csv'));
P = paired_table(done, 'mass_factor', 'controller', C.experiments.bootstrap.pairs, ...
    {'rmse_m', 'worst_gust_m', 'sat_share'}, C.experiments.bootstrap);
writetable(P, fullfile(folder, 'pairs.csv'));
end
