function T = e8_compute(outDir, C, payload, seed)
%E8_COMPUTE  Controller time per step and the MPC's size, on the normal and stress paths (E8).
%   T = e8_compute(outDir, C, payload, seed) flies each controller once on the normal
%   figure of eight and once on the headline stress case, both through the headline gust
%   with one turbulence seed, on one computation thread (set by run_all). For each flight
%   it reports the median, 99th percentile and largest controller time per step and, for
%   the MPC, the median time on steps that needed quadprog and on steps that did not,
%   with the number of decision variables and the memory of its stored matrices.
%   Times depend on the machine; they compare controllers on the same machine only.
%   The stress case is then flown again with PID and LQR and prioritised desaturation, to
%   time the limiting step after the controller against plain clipping.
%   Writes outDir/compute/compute.csv and limiting.csv.
folder = fullfile(outDir, 'compute');
if ~isfolder(folder)
    mkdir(folder);
end
amp = C.wind.gust.headline_amplitude_m_per_s;
cases = {'normal', flight_setup(C, payload); 'stress', stress_setup(C, payload)};
rows = cell(0, 11);
limits = cell(0, 8);
for k = 1:size(cases, 1)
    F = cases{k, 2};
    W = quadwind.wind.make(C.wind, amp, seed, F.tEnd + 1, ...
        1 / (C.control.control_rate_hz * F.substeps));
    for i = 1:3
        c = F.ctrls{i};
        log = quadwind.sim.fly(c, F.V, F.R, W, 'substeps', F.substeps, 'steps', F.steps);
        t = log.compute(1:log.steps) * 1e6;
        q = log.qp(1:log.steps);
        nVar = 0;
        kB = 0;
        if strcmp(c.name, 'mpc')
            M = c.design;
            nVar = size(M.H, 1);
            kB = 8 * (numel(M.H) + numel(M.F) + numel(M.Kunc)) / 1024;
        end
        rows(end + 1, :) = {cases{k, 1}, c.name, log.steps, median(t), prctile99(t), ...
            max(t), mean(q), median_or_nan(t(q)), median_or_nan(t(~q)), nVar, kB}; %#ok<AGROW>
        fprintf('compute %-6s %-4s median %.1f us  p99 %.1f us  max %.1f us  qp %.3f\n', ...
            cases{k, 1}, c.name, median(t), prctile99(t), max(t), mean(q));
        if strcmp(cases{k, 1}, 'stress') && ~strcmp(c.name, 'mpc')
            limits(end + 1, :) = limiting_row(c.name, 'clip', log); %#ok<AGROW>
            log = quadwind.sim.fly(c, F.V, F.R, W, 'substeps', F.substeps, ...
                'steps', F.steps, 'desaturate', true);
            limits(end + 1, :) = limiting_row(c.name, 'desat', log); %#ok<AGROW>
        end
    end
end
T = cell2table(rows, 'VariableNames', {'scenario', 'controller', 'steps', 'median_us', ...
    'p99_us', 'max_us', 'qp_share', 'median_us_with_qp', 'median_us_without_qp', ...
    'mpc_decision_variables', 'mpc_matrices_kB'});
writetable(T, fullfile(folder, 'compute.csv'));
L = cell2table(limits, 'VariableNames', {'controller', 'allocation', 'steps', ...
    'controller_median_us', 'limiting_median_us', 'limiting_p99_us', 'limiting_max_us', ...
    'limiting_median_us_when_cut'});
writetable(L, fullfile(folder, 'limiting.csv'));
end

function row = limiting_row(name, allocation, log)
%LIMITING_ROW  Times of the step that limits the motor commands, for one flight.
n = log.steps;
t = log.limiting(1:n) * 1e6;
row = {name, allocation, n, median(log.compute(1:n)) * 1e6, median(t), prctile99(t), ...
    max(t), median_or_nan(t(log.clip(1:n)))};
fprintf('limiting %-4s %-5s median %.1f us  p99 %.1f us  median when cut %.1f us\n', ...
    row{[1, 2, 5, 6, 8]});
end

function v = prctile99(x)
x = sort(x);
pos = 1 + (numel(x) - 1) * 0.99;
lo = floor(pos);
hi = min(lo + 1, numel(x));
v = x(lo) + (pos - lo) * (x(hi) - x(lo));
end

function v = median_or_nan(x)
if isempty(x)
    v = NaN;
else
    v = median(x);
end
end
