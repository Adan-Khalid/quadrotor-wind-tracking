function make_figures(outDir, C, payload)
%MAKE_FIGURES  Draw the result figures from the tables the experiments wrote.
%   make_figures(outDir, C, payload) reads the flight tables under outDir and draws, each
%   next to its table: the thrust margin per payload (design), the gust and turbulence
%   over one flight (wind), the scores and the MPC's paired differences against gust
%   strength, against the motor demand of faster laps, against payload and against the
%   mass the controllers were designed for, the desaturation ablation, rule-based against
%   tuned designs, the headline stress case with and without the gust, the closed-loop
%   poles of the designs, and the compute per step. A figure whose table is missing is
%   skipped
%   with a message, so a partial run still draws what it can.
B = C.experiments.bootstrap;
B = struct('resamples', B.resamples, 'seed', B.seed);
amp = C.wind.gust.headline_amplitude_m_per_s;
thrust_margin(outDir, C, payload);
poles_figure(outDir);
wind_figure(outDir, C);
sweep(outDir, 'gust_sweep', 'amplitude_m_per_s', 'Gust strength (m/s)', ...
    'metrics_vs_gust.png', 'Normal path through gusts of growing strength', B);
sweep(outDir, 'stress', 'target_share', ...
    {'Peak motor thrust the path itself needs', '(share of the limit)'}, ...
    'metrics_vs_share.png', 'Faster laps through the gust', B, ...
    @(T) T.gust_m_per_s == amp);
sweep(outDir, 'payload', 'payload_kg', 'Payload (kg)', 'metrics_vs_payload.png', ...
    'Normal path through the gust, growing payload', B);
sweep(outDir, 'model_error', 'mass_factor', ...
    {'Mass the controllers were designed for', '(times the true mass)'}, 'mass_error.png', ...
    'Wrong mass in the design, fast laps through the gust', B);
desat_figure(outDir, C, B);
gust_effect_figure(outDir, C, B);
tuning_figure(outDir, C, B);
compute_figure(outDir);
end

function thrust_margin(outDir, C, payload)
S = quadwind.report.style();
payloads = C.experiments.payload.options_kg(:)';
Ts = 1 / C.control.control_rate_hz;
tEnd = C.trajectory.ramp_s + C.trajectory.laps * C.trajectory.period_s;
[hover, peak] = deal(zeros(size(payloads)));
for k = 1:numel(payloads)
    V = quadwind.vehicle.params(C.vehicle, payloads(k));
    hover(k) = V.fHover / V.fMax;
    peak(k) = quadwind.traj.peak_share(C.trajectory, V, Ts, tEnd);
end
[fig, tl] = quadwind.report.new_figure(S, 700, 430, 1, 1);
cleanup = onCleanup(@() close(fig));
ax = nexttile(tl);
hold(ax, 'on');
b = bar(ax, payloads, [hover; peak]', 0.8, 'EdgeColor', 'none');
b(1).FaceColor = S.muted;
b(2).FaceColor = S.ctrl(3).color;
b(1).DisplayName = 'Hover';
b(2).DisplayName = 'Peak along the normal figure of eight, still air';
yline(ax, 0.9, '--', 'Payload rule: peak below 0.9', 'Color', S.text, ...
    'LabelHorizontalAlignment', 'left', 'HandleVisibility', 'off');
yline(ax, 1, '-', 'Motor limit', 'Color', S.limit, 'LineWidth', 1.2, ...
    'LabelHorizontalAlignment', 'left', 'HandleVisibility', 'off');
ylim(ax, [0, 1.15]);
xticks(ax, payloads);
names = arrayfun(@(p) sprintf('%g', p), payloads, 'UniformOutput', false);
k = find(abs(payloads - payload) < 1e-9, 1);
if ~isempty(k)
    names{k} = sprintf('%g (chosen)', payloads(k));
end
xticklabels(ax, names);
xlabel(ax, 'Payload (kg)');
ylabel(ax, 'Thrust per motor / limit');
quadwind.report.style_axes(ax, S);
legend(ax, 'Location', 'southoutside', 'TextColor', S.text, 'Color', S.surface, ...
    'EdgeColor', S.grid);
title(tl, 'Thrust margin of the x500 model', 'Color', S.text, 'FontSize', S.font + 1);
quadwind.report.save_figure(fig, fullfile(outDir, 'design', 'thrust_margin.png'), S.dpi);
end

function wind_figure(outDir, C)
S = quadwind.report.style();
G = C.wind.gust;
amp = G.headline_amplitude_m_per_s;
tEnd = C.trajectory.ramp_s + C.trajectory.laps * C.trajectory.period_s;
h = 1 / (C.control.control_rate_hz * C.control.integrator_substeps);
seeds = C.wind.seeds.tuning(1:3);
t = 0:0.01:tEnd;
greys = [S.text; S.tick; S.muted];
[fig, tl] = quadwind.report.new_figure(S, 1000, 520, 2, 1);
cleanup = onCleanup(@() close(fig));
ax1 = nexttile(tl);
ax2 = nexttile(tl);
hold(ax1, 'on');
hold(ax2, 'on');
for j = 1:numel(seeds)
    W = quadwind.wind.make(C.wind, amp, seeds(j), tEnd + 1, h);
    w = zeros(3, numel(t));
    for k = 1:numel(t)
        w(:, k) = quadwind.wind.at(W, t(k));
    end
    plot(ax1, t, W.gustDir' * w, '-', 'Color', greys(j, :), 'LineWidth', 1, ...
        'DisplayName', sprintf('Turbulence seed %d', seeds(j)));
    plot(ax2, t, w(3, :), '-', 'Color', greys(j, :), 'LineWidth', 1, 'HandleVisibility', 'off');
end
g = arrayfun(@(tk) quadwind.wind.gust(tk, W.gust), t);
plot(ax1, t, W.gustDir' * W.mean + g, '--', 'Color', S.limit, 'LineWidth', 1.4, ...
    'DisplayName', 'Mean wind plus gust, no turbulence');
gw = [G.start_s, G.start_s + G.rise_s + G.hold_s + G.fall_s];
for ax = [ax1, ax2]
    xlim(ax, [0, tEnd]);
    yl = ax.YLim;
    band = patch(ax, gw([1, 2, 2, 1]), yl([1, 1, 2, 2]), S.gust, 'EdgeColor', 'none', ...
        'HandleVisibility', 'off');
    uistack(band, 'bottom');
    ax.YLim = yl;
    quadwind.report.style_axes(ax, S);
end
ylabel(ax1, 'Wind along the gust (m/s)');
ylabel(ax2, 'Vertical wind (m/s)');
xlabel(ax2, 'Time (s)');
lg = legend(ax1, 'Orientation', 'horizontal', 'TextColor', S.text, 'Color', S.surface, ...
    'EdgeColor', S.grid);
lg.Layout.Tile = 'south';
title(tl, sprintf('Wind over one flight: %g m/s gust (shaded) on mean wind and turbulence', ...
    amp), 'Color', S.text, 'FontSize', S.font + 1);
quadwind.report.save_figure(fig, fullfile(outDir, 'wind', 'gust_and_turbulence.png'), S.dpi);
end

function sweep(outDir, folder, xVar, xLabel, name, titleText, B, keep)
file = fullfile(outDir, folder, 'flights.csv');
T = flight_rows('load', file);
if isempty(T)
    fprintf('no %s, figure skipped\n', file);
    return
end
if nargin > 7
    T = T(keep(T), :);
end
quadwind.report.metric_panels(T, xVar, xLabel, fullfile(outDir, folder, name), titleText, B);
pairsFile = fullfile(outDir, folder, 'pairs.csv');
if isfile(pairsFile)
    P = readtable(pairsFile, 'TextType', 'char');
    quadwind.report.pair_panels(P, xVar, xLabel, ...
        fullfile(outDir, folder, 'paired_differences.png'), [titleText, ', paired by seed']);
end
end

function R = headline_stress(outDir, C)
R = flight_rows('load', fullfile(outDir, 'stress', 'flights.csv'));
if ~isempty(R)
    R = R(abs(R.target_share - C.trajectory.stress.headline_share) < 1e-9 & ...
        R.gust_m_per_s == C.wind.gust.headline_amplitude_m_per_s, :);
end
end

function item = make_item(name, key, alpha, T)
S = quadwind.report.style();
item = struct('name', name, 'color', S.ctrl(strcmp({S.ctrl.key}, key)).color, ...
    'alpha', alpha, 'T', T);
end

function desat_figure(outDir, C, B)
D = flight_rows('load', fullfile(outDir, 'desat', 'flights.csv'));
if isempty(D)
    fprintf('no desaturation table, figure skipped\n');
    return
end
R = headline_stress(outDir, C);
items = struct('name', {}, 'color', {}, 'alpha', {}, 'T', {});
labels = struct('pid', 'PID', 'lqr', 'LQR');
for key = {'pid', 'lqr'}
    k = key{1};
    items(end + 1) = make_item([labels.(k), ', clipping'], k, 0.35, ...
        D(strcmp(D.controller, k) & strcmp(D.allocation, 'clip'), :)); %#ok<AGROW>
    items(end + 1) = make_item([labels.(k), ', desaturation'], k, 1, ...
        D(strcmp(D.controller, k) & strcmp(D.allocation, 'desat'), :)); %#ok<AGROW>
end
if ~isempty(R)
    M = R(strcmp(R.controller, 'mpc') & ismember(R.seed, unique(D.seed)), :);
    items(end + 1) = make_item('MPC', 'mpc', 1, M);
end
quadwind.report.bar_panels(items, fullfile(outDir, 'desat', 'ablation.png'), ...
    'Clipping against prioritised desaturation, fast laps through the gust', B);
end

function gust_effect_figure(outDir, C, B)
R = flight_rows('load', fullfile(outDir, 'stress', 'flights.csv'));
if isempty(R) || ~any(R.gust_m_per_s == 0)
    fprintf('no gust-free stress flights, figure skipped\n');
    return
end
amp = C.wind.gust.headline_amplitude_m_per_s;
R = R(abs(R.target_share - C.trajectory.stress.headline_share) < 1e-9, :);
items = struct('name', {}, 'color', {}, 'alpha', {}, 'T', {});
names = {'pid', 'PID'; 'lqr', 'LQR'; 'mpc', 'MPC'};
for i = 1:3
    k = names{i, 1};
    items(end + 1) = make_item([names{i, 2}, ', no gust'], k, 0.35, ...
        R(strcmp(R.controller, k) & R.gust_m_per_s == 0, :)); %#ok<AGROW>
    items(end + 1) = make_item(sprintf('%s, %g m/s gust', names{i, 2}, amp), k, 1, ...
        R(strcmp(R.controller, k) & R.gust_m_per_s == amp, :)); %#ok<AGROW>
end
quadwind.report.bar_panels(items, fullfile(outDir, 'stress', 'gust_effect.png'), ...
    'Fast laps with and without the gust, same turbulence seeds', B);
end

function poles_figure(outDir)
file = fullfile(outDir, 'design', 'closed_loop_poles.csv');
if ~isfile(file)
    fprintf('no pole table, figure skipped\n');
    return
end
T = readtable(file, 'TextType', 'char');
S = quadwind.report.style();
[fig, tl] = quadwind.report.new_figure(S, 760, 460, 1, 1);
cleanup = onCleanup(@() close(fig));
ax = nexttile(tl);
hold(ax, 'on');
shape = struct('pid', 'o', 'lqr', 's');
for key = {'pid', 'lqr'}
    k = key{1};
    sel = strcmp(T.controller, k);
    c = S.ctrl(strcmp({S.ctrl.key}, k));
    scatter(ax, T.natural_frequency_rad_per_s(sel), T.damping(sel), 48, c.color, ...
        shape.(k), 'filled', 'MarkerFaceAlpha', 0.75, 'DisplayName', c.label);
end
set(ax, 'XScale', 'log');
f = T.natural_frequency_rad_per_s(T.natural_frequency_rad_per_s > 0);
xlim(ax, [min(f) / 1.4, max(f) * 1.4]);
ylim(ax, [0, 1.08]);
xlabel(ax, 'Natural frequency of the pole (rad/s)');
ylabel(ax, 'Damping ratio');
quadwind.report.style_axes(ax, S);
legend(ax, 'Location', 'southoutside', 'Orientation', 'horizontal', 'TextColor', S.text, ...
    'Color', S.surface, 'EdgeColor', S.grid);
title(tl, {'Closed-loop poles on the hover model', ...
    '(the MPC gives the LQR''s command when no bound is active)'}, 'Color', S.text, ...
    'FontSize', S.font + 1);
quadwind.report.save_figure(fig, fullfile(outDir, 'design', 'closed_loop_poles.png'), S.dpi);
end

function tuning_figure(outDir, C, B)
T = flight_rows('load', fullfile(outDir, 'tuning', 'flights.csv'));
R = headline_stress(outDir, C);
if isempty(T) || isempty(R)
    fprintf('no tuning or stress table, figure skipped\n');
    return
end
common = intersect(unique(R.seed), unique(T.seed));
titleText = 'Rule-based against tuned designs, fast laps through the gust, same seeds';
if isempty(common)
    titleText = 'Rule-based against tuned designs (different seeds: quick run only)';
else
    R = R(ismember(R.seed, common), :);
    T = T(ismember(T.seed, common), :);
end
items = struct('name', {}, 'color', {}, 'alpha', {}, 'T', {});
names = {'pid', 'PID'; 'lqr', 'LQR'; 'mpc', 'MPC'};
for i = 1:3
    k = names{i, 1};
    items(end + 1) = make_item([names{i, 2}, ', rule-based'], k, 0.35, ...
        R(strcmp(R.controller, k), :)); %#ok<AGROW>
    items(end + 1) = make_item([names{i, 2}, ', tuned'], k, 1, ...
        T(strcmp(T.controller, k), :)); %#ok<AGROW>
end
quadwind.report.bar_panels(items, fullfile(outDir, 'tuning', 'tuned_vs_rule.png'), ...
    titleText, B);
end

function compute_figure(outDir)
file = fullfile(outDir, 'compute', 'compute.csv');
if ~isfile(file)
    fprintf('no %s, figure skipped\n', file);
    return
end
T = readtable(file, 'TextType', 'char');
S = quadwind.report.style();
cases = {'normal', 'Normal path (no motor limit reached)'; ...
    'stress', 'Fast laps (limits reached)'};
[fig, tl] = quadwind.report.new_figure(S, 1000, 430, 1, 2);
cleanup = onCleanup(@() close(fig));
for c = 1:size(cases, 1)
    ax = nexttile(tl);
    hold(ax, 'on');
    for i = 1:numel(S.ctrl)
        r = T(strcmp(T.scenario, cases{c, 1}) & strcmp(T.controller, S.ctrl(i).key), :);
        if isempty(r)
            continue
        end
        bar(ax, i - 0.18, r.median_us(1), 0.34, 'FaceColor', S.ctrl(i).color, ...
            'EdgeColor', 'none', 'BaseValue', 1);
        bar(ax, i + 0.18, r.p99_us(1), 0.34, 'FaceColor', S.ctrl(i).color, ...
            'FaceAlpha', 0.35, 'EdgeColor', S.ctrl(i).color, 'BaseValue', 1);
    end
    set(ax, 'YScale', 'log');
    inCase = strcmp(T.scenario, cases{c, 1});
    top = max([T.median_us(inCase); T.p99_us(inCase)]);
    ylim(ax, [1, 10^ceil(log10(1.5 * top))]);
    xticks(ax, 1:numel(S.ctrl));
    xticklabels(ax, {'PID', 'LQR', 'MPC'});
    ylabel(ax, 'Controller time per step (\mus)');
    quadwind.report.style_axes(ax, S);
    title(ax, cases{c, 2}, 'FontSize', S.font, 'Color', S.text);
end
title(tl, ['Compute per control step on one thread: median (solid) and 99th ', ...
    'percentile (light)'], 'Color', S.text, 'FontSize', S.font + 1);
quadwind.report.save_figure(fig, fullfile(outDir, 'compute', 'timing.png'), S.dpi);
end
