function T = e10_mass_desat(outDir, C, payload, factors, seeds)
%E10_MASS_DESAT  Wrong design mass again, PID and LQR with prioritised desaturation (E10).
%   T = e10_mass_desat(outDir, C, payload, factors, seeds) repeats the wrong-mass flights
%   of e6_model_error (same designs, seeds and headline stress case) for PID and LQR, with
%   quadwind.ctrl.desaturate in place of plain clipping. It asks whether the MPC's lead
%   under a wrong mass is still there against a better limiting step. Writes
%   outDir/mass_desat/flights.csv (resumable), summary.csv and against_mpc.csv: each of
%   the two minus the MPC of e6_model_error, paired on the seed, per mass factor.
folder = fullfile(outDir, 'mass_desat');
if ~isfolder(folder)
    mkdir(folder);
end
file = fullfile(folder, 'flights.csv');
done = flight_rows('load', file);
F = stress_setup(C, payload);
amp = C.wind.gust.headline_amplitude_m_per_s;
names = C.experiments.desaturation.controllers;
for factor = factors(:)'
    Vd = scale_mass(F.V, factor);
    R = quadwind.traj.reference(F.C.trajectory, Vd, F.R.t);
    for seed = seeds(:)'
        W = [];
        for i = 1:numel(names)
            key = struct('controller', names{i}, 'mass_factor', factor, 'seed', seed);
            if flight_rows('has', done, key)
                continue
            end
            if isempty(W)
                W = quadwind.wind.make(C.wind, amp, seed, F.tEnd + 1, ...
                    1 / (C.control.control_rate_hz * F.substeps));
            end
            c = quadwind.ctrl.make(names{i}, Vd, C.control);
            log = quadwind.sim.fly(c, F.V, R, W, 'substeps', F.substeps, ...
                'steps', F.steps, 'desaturate', true);
            row = score_row(key, log, F);
            done = flight_rows('add', done, row, file);
            fprintf('mass x%.2f desat seed %4d %-4s rmse %.4f worst %.4f\n', factor, seed, ...
                names{i}, row.rmse_m, row.worst_gust_m);
        end
    end
end
T = group_means(done, {'mass_factor', 'controller'});
writetable(T, fullfile(folder, 'summary.csv'));
M = flight_rows('load', fullfile(outDir, 'model_error', 'flights.csv'));
if isempty(M)
    fprintf('no flights of the wrong-mass experiment, no comparison with the MPC\n');
    return
end
cols = {'controller', 'mass_factor', 'seed', 'rmse_m', 'worst_gust_m', 'diverged'};
both = [M(strcmp(M.controller, 'mpc'), cols); done(:, cols)];
P = paired_table(both, 'mass_factor', 'controller', cellfun(@(n) {n, 'mpc'}, ...
    names(:)', 'UniformOutput', false), {'rmse_m', 'worst_gust_m'}, C.experiments.bootstrap);
writetable(P, fullfile(folder, 'against_mpc.csv'));
end
