function make_readme_assets(outDir, C, payload, seed, assetDir)
%MAKE_README_ASSETS  Hero figure, flight animation and social preview for the README.
%   make_readme_assets(outDir, C, payload, seed, assetDir) flies the three controllers once
%   through the headline stress case and the headline gust with turbulence seed seed (the
%   first scoring seed in a full run, fixed in config/wind.json before the full run), then
%   writes to
%   assetDir: hero.png (top view of the paths with the gust marked, and the most loaded
%   motor's thrust against time), flight.gif (the animation) and social-preview.png
%   (1280 x 640: top view, title, and the headline worst deviations from
%   outDir/stress/summary.csv).
if ~isfolder(assetDir)
    mkdir(assetDir);
end
F = stress_setup(C, payload);
G = C.wind.gust;
amp = G.headline_amplitude_m_per_s;
W = quadwind.wind.make(C.wind, amp, seed, F.tEnd + 1, ...
    1 / (C.control.control_rate_hz * F.substeps));
logs = cell(1, 3);
for i = 1:3
    logs{i} = quadwind.sim.fly(F.ctrls{i}, F.V, F.R, W, 'substeps', F.substeps, ...
        'steps', F.steps);
end
window = [G.start_s, G.start_s + G.rise_s + G.hold_s + G.fall_s];
quadwind.report.plot_flights(logs, fullfile(assetDir, 'hero.png'), ...
    sprintf(['Fast laps (the path alone needs %.0f %% of the motor limit), %g m/s gust, ', ...
    'turbulence seed %d'], 100 * F.share, amp, seed), window, F.V.fMax, ...
    'gustDir', W.gustDir, 'gustLabel', sprintf('Gust up to %g m/s', amp));
quadwind.report.animate_flights(logs, W, fullfile(assetDir, 'flight.gif'), F.V);
social_preview(logs, fullfile(assetDir, 'social-preview.png'), result_line(outDir, C));
end

function line = result_line(outDir, C)
file = fullfile(outDir, 'stress', 'summary.csv');
line = '';
if ~isfile(file)
    return
end
T = readtable(file, 'TextType', 'char');
T = T(abs(T.target_share - C.trajectory.stress.headline_share) < 1e-9 & ...
    T.gust_m_per_s == C.wind.gust.headline_amplitude_m_per_s, :);
keys = {'pid', 'lqr', 'mpc'};
v = nan(1, 3);
for i = 1:3
    r = T(strcmp(T.controller, keys{i}), :);
    if ~isempty(r)
        v(i) = r.mean_worst_gust_m(1);
    end
end
if all(isfinite(v))
    word = 'seeds';
    if T.seeds(1) == 1
        word = 'seed';
    end
    line = {sprintf('Worst deviation in the gust, mean of %d turbulence %s:', T.seeds(1), ...
        word), sprintf('PID %.2f m,  LQR %.2f m,  MPC %.2f m', v)};
end
end

function social_preview(logs, file, resultLine)
S = quadwind.report.style();
W = 1280;
H = 640;
fig = figure('WindowStyle', 'normal', 'Units', 'pixels', 'Color', S.surface, ...
    'Position', [20, 20, W, H]);
cleanup = onCleanup(@() close(fig));
ax = axes(fig, 'Position', [0.04, 0.12, 0.46, 0.76]);
hold(ax, 'on');
ref = logs{1}.pRef;
plot(ax, ref(1, :), ref(2, :), '--', 'Color', S.reference, 'LineWidth', 1.5);
for i = 1:numel(logs)
    n = logs{i}.steps;
    plot(ax, logs{i}.p(1, 1:n), logs{i}.p(2, 1:n), 'Color', S.ctrl(i).color, ...
        'LineWidth', 2.2);
end
axis(ax, 'equal');
axis(ax, 'off');
txt = axes(fig, 'Position', [0.53, 0.08, 0.44, 0.84]);
hold(txt, 'on');
axis(txt, 'off');
xlim(txt, [0, 1]);
ylim(txt, [0, 1]);
text(txt, 0, 0.86, {'Quadrotor Trajectory', 'Tracking in Wind'}, 'FontSize', 34, ...
    'FontWeight', 'bold', 'Color', S.text, 'VerticalAlignment', 'top');
text(txt, 0, 0.50, {'Cascaded PID, LQR and an MPC that respects', ...
    'motor thrust limits, one figure of eight, one gust'}, 'FontSize', 17, ...
    'Color', S.tick, 'VerticalAlignment', 'top');
y = 0.30;
for i = 1:numel(S.ctrl)
    plot(txt, [0, 0.06], [y, y], '-', 'Color', S.ctrl(i).color, 'LineWidth', 4);
    text(txt, 0.08, y, S.ctrl(i).label, 'FontSize', 15, 'Color', S.text);
    y = y - 0.07;
end
if ~isempty(resultLine)
    text(txt, 0, 0.0, resultLine, 'FontSize', 14, 'Color', S.tick, 'Interpreter', 'none', ...
        'VerticalAlignment', 'bottom');
end
text(txt, 1, 0.97, 'Simulation, MATLAB', 'FontSize', 13, 'Color', S.muted, ...
    'HorizontalAlignment', 'right');
drawnow;
frame = getframe(fig);
img = quadwind.report.resize_image(frame.cdata, H, W);
imwrite(img, file);
fprintf('saved %s (%d x %d)\n', file, W, H);
end
