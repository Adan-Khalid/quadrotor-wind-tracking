function make_readme_assets(outDir, C, payload, seed, assetDir)
%MAKE_README_ASSETS  Hero figure, flight animation and social preview for the README.
%   make_readme_assets(outDir, C, payload, seed, assetDir) flies the three controllers once
%   through the headline stress case and the headline gust with turbulence seed seed (the
%   first scoring seed in a full run, fixed in config/wind.json before the full run), then
%   writes to assetDir: hero.png (top view of the paths with the gust marked, and the most
%   loaded motor's thrust against time), flight.gif (the three controllers side by side in
%   3D, quadwind.report.animate_flights) and social-preview.png (1280 x 640: a shaded 3D
%   scene of the MPC drone in the gust with the MPC and LQR tracks, the title, and the
%   headline worst deviations read from outDir/stress/summary.csv).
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
[worst, nSeeds] = headline_worst(outDir, C);
social_preview(logs, W, F.V, G, fullfile(assetDir, 'social-preview.png'), worst, nSeeds);
end

function [v, nSeeds] = headline_worst(outDir, C)
%HEADLINE_WORST  Mean worst gust deviation per controller in the headline stress case.
file = fullfile(outDir, 'stress', 'summary.csv');
v = nan(1, 3);
nSeeds = 0;
if ~isfile(file)
    return
end
T = readtable(file, 'TextType', 'char');
T = T(abs(T.target_share - C.trajectory.stress.headline_share) < 1e-9 & ...
    T.gust_m_per_s == C.wind.gust.headline_amplitude_m_per_s, :);
keys = {'pid', 'lqr', 'mpc'};
for i = 1:3
    r = T(strcmp(T.controller, keys{i}), :);
    if ~isempty(r)
        v(i) = r.mean_worst_gust_m(1);
        nSeeds = r.seeds(1);
    end
end
end

function social_preview(logs, W, V, G, file, worst, nSeeds)
%SOCIAL_PREVIEW  1280 x 640 picture: the flight in 3D, the title and the headline result.
S = quadwind.report.style();
amp = G.headline_amplitude_m_per_s;
window = [G.start_s, G.start_s + G.rise_s + G.hold_s + G.fall_s];
wPx = 1280;
hPx = 640;
fig = figure('WindowStyle', 'normal', 'Units', 'pixels', 'Color', S.surface, ...
    'Position', [20, 20, wPx, hPx], 'Renderer', 'opengl');
cleanup = onCleanup(@() close(fig));
backdrop(fig, hPx);

ax = axes(fig, 'Position', [0.37, -0.04, 0.64, 1.08], 'Color', 'none');
n = min(cellfun(@(L) L.steps, logs));
t = logs{1}.t(1:n);
ref = logs{1}.pRef(:, 1:n);
inGust = t >= window(1) & t <= window(2);
sc = quadwind.report.flight_scene(ax, ref, ref(:, inGust), W.gustDir, 'view', [-38, 22], ...
    'streaks', 14);
lap = t >= window(1) - 0.6 & t <= window(2) + 0.6;
for i = 2:numel(logs)
    plot3(ax, logs{i}.p(1, lap), logs{i}.p(2, lap), logs{i}.p(3, lap), '-', ...
        'Color', S.ctrl(i).color, 'LineWidth', 3);
end
L = logs{end};
k = steepest_bank(L, t, G);
Rb = quadwind.vehicle.quat_to_rot(quadwind.vehicle.euler_to_quat(L.eta(:, k)));
scale = 2.5;
shadow = quadwind.report.draw_quadrotor(ax, V, S.ctrl(end).color, 'shadow', true);
shadow.Matrix = quadwind.report.pose_matrix(L.p(:, k), Rb, scale, sc.floorZ + 0.003);
body = quadwind.report.draw_quadrotor(ax, V, S.ctrl(end).color, 'detail', 28);
body.Matrix = quadwind.report.pose_matrix(L.p(:, k), Rb, scale);
where = mean(ref(:, inGust), 2) - 1.9 * W.gustDir + [0; 0; 0.75];
text(ax, where(1), where(2), where(3), sprintf('%g m/s gust', amp), 'Color', ...
    [0.20, 0.45, 0.75], 'FontSize', 13, 'FontWeight', 'bold', 'HorizontalAlignment', 'center');
camzoom(ax, 1.12);

txt = axes(fig, 'Position', [0.045, 0.07, 0.36, 0.86], 'Color', 'none');
hold(txt, 'on');
axis(txt, 'off');
xlim(txt, [0, 1]);
ylim(txt, [0, 1]);
text(txt, 0, 1, 'MATLAB simulation of the PX4 x500 quadrotor', 'FontSize', 12, ...
    'Color', S.muted, 'VerticalAlignment', 'top');
text(txt, 0, 0.92, {'Quadrotor trajectory', 'tracking in wind'}, 'FontSize', 30, ...
    'FontWeight', 'bold', 'Color', S.text, 'VerticalAlignment', 'top');
text(txt, 0, 0.6, {'Cascaded PID, LQR and an MPC that knows', ...
    'the motor thrust limits, on fast laps', sprintf('through a %g m/s gust', amp)}, ...
    'FontSize', 15, 'Color', S.tick, 'VerticalAlignment', 'top');
if all(isfinite(worst))
    headline(txt, S, worst, nSeeds, amp);
end
drawnow;
frame = getframe(fig);
img = quadwind.report.resize_image(frame.cdata, hPx, wPx);
imwrite(img, file);
fprintf('saved %s (%d x %d)\n', file, wPx, hPx);
end

function backdrop(fig, hPx)
%BACKDROP  A soft vertical gradient behind everything, pale sky at the top.
bg = axes(fig, 'Position', [0, 0, 1, 1]);
top = [0.905, 0.93, 0.955];
bottom = [0.985, 0.985, 0.978];
w = linspace(0, 1, hPx)';
img = reshape([(1 - w) * top(1) + w * bottom(1), (1 - w) * top(2) + w * bottom(2), ...
    (1 - w) * top(3) + w * bottom(3)], hPx, 1, 3);
image(bg, [0, 1], [0, 1], repmat(img, 1, 2, 1));
axis(bg, 'off');
bg.YDir = 'reverse';
bg.HandleVisibility = 'off';
end

function headline(ax, S, worst, nSeeds, amp)
%HEADLINE  The one headline result: the MPC's worst deviation in the gust, the others below.
number = text(ax, 0, 0.29, sprintf('%.2f m', worst(3)), 'FontSize', 44, ...
    'FontWeight', 'bold', 'Color', S.ctrl(3).color);
e = number.Extent;
text(ax, e(1) + e(3) + 0.03, 0.29, {'MPC worst deviation', sprintf('in the %g m/s gust', amp)}, ...
    'FontSize', 15, 'Color', S.text);
text(ax, 0, 0.14, sprintf('LQR %.2f m, PID %.2f m (mean of %d seeds)', worst(2), worst(1), ...
    nSeeds), 'FontSize', 14, 'Color', S.tick);
end

function k = steepest_bank(L, t, G)
%STEEPEST_BANK  Step of the MPC's largest tilt while the gust blows at full strength.
from = G.start_s + G.rise_s;
candidates = find(t >= from & t <= from + G.hold_s);
tilt = zeros(size(candidates));
for j = 1:numel(candidates)
    R = quadwind.vehicle.quat_to_rot(quadwind.vehicle.euler_to_quat(L.eta(:, candidates(j))));
    tilt(j) = R(3, 3);
end
[~, m] = min(tilt);
k = candidates(m);
end
