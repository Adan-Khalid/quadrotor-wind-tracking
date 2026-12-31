function make_readme_assets(outDir, C, payload, seed, assetDir)
%MAKE_README_ASSETS  Hero figure, flight animation and social preview for the README.
%   make_readme_assets(outDir, C, payload, seed, assetDir) flies the three controllers once
%   through the headline stress case and the headline gust with turbulence seed seed (the
%   first scoring seed in a full run, fixed in config/wind.json before the full run), then
%   writes to assetDir: hero.png (top view of the paths with the gust marked, and the most
%   loaded motor's thrust against time), flight.gif (the three controllers side by side in
%   3D, quadwind.report.animate_flights) and social-preview.png (1280 x 640: the MPC
%   drone at its steepest tilt in the gust with the MPC and LQR tracks, over a photo of a
%   hilltop, with the title and the headline worst deviations read from
%   outDir/gust_timing/summary.csv).
%   The pictures start from third-party files listed in config/visuals.json and fetched
%   into tempdir (quadwind.report.visual_resources): PX4's x500 simulator model, drawn at
%   each logged position and attitude, a photo of grass seen from above as the ground,
%   and the hilltop photo behind the preview.
if ~isfolder(assetDir)
    mkdir(assetDir);
end
R = quadwind.report.visual_resources(C.visuals, fullfile(tempdir, 'quadwind_visuals'));
D = C.visuals.drawing;
models = quadwind.report.sdf_model(R.x500, [D.gif_share, D.shadow_share, D.preview_share]);
fprintf('x500 model with %d, %d and %d triangles\n', models.triangles);
look.model = models(1);
look.shadow = models(2);
look.ground = struct('image', imread(R.ground), 'widthM', C.visuals.ground.width_m);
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
quadwind.report.animate_flights(logs, W, fullfile(assetDir, 'flight.gif'), F.V, look);
[worst, nStarts] = headline_worst(outDir, C);
social_preview(logs, G, fullfile(assetDir, 'social-preview.png'), worst, nStarts, models(3), ...
    R.sky, C.visuals.sky.crop_px, payload);
end

function [v, nStarts] = headline_worst(outDir, C)
%HEADLINE_WORST  Mean worst gust deviation on the fast laps with the gust's start spread over
%   one lap (E11, the direction of the other experiments): PID, LQR and MPC, then the LQR
%   with prioritised desaturation. nStarts is the number of start times averaged, one per seed.
file = fullfile(outDir, 'gust_timing', 'summary.csv');
v = nan(1, 4);
nStarts = 0;
if ~isfile(file)
    return
end
T = readtable(file, 'TextType', 'char');
T = T(T.toward_deg == C.wind.gust.toward_deg_from_east, :);
keys = {'pid clip', 'lqr clip', 'mpc', 'lqr desat'};
for i = 1:numel(keys)
    r = T(strcmp(T.design, keys{i}), :);
    if ~isempty(r)
        v(i) = r.mean_worst_gust_m(1);
        nStarts = r.seeds(1) - r.diverged(1);
    end
end
end

function social_preview(logs, G, file, worst, nStarts, model, skyFile, crop, payload)
%SOCIAL_PREVIEW  1280 x 640 picture: the x500 in the gust over a hilltop photo, the title
%   and the headline result. The photo is darkened towards the left for the text.
S = quadwind.report.style();
amp = G.headline_amplitude_m_per_s;
window = [G.start_s, G.start_s + G.rise_s + G.hold_s + G.fall_s];
wPx = 1280;
hPx = 640;
fig = figure('WindowStyle', 'normal', 'Units', 'pixels', 'Color', [0, 0, 0], ...
    'Position', [20, 20, wPx, hPx], 'Renderer', 'opengl');
cleanup = onCleanup(@() close(fig));
warned = warning('off', 'MATLAB:hg:DiceyTransformMatrix');
restore = onCleanup(@() warning(warned));
photo_backdrop(fig, skyFile, crop, wPx, hPx);

ax = axes(fig, 'Position', [0.37, -0.04, 0.64, 1.08], 'Color', 'none');
hold(ax, 'on');
n = min(cellfun(@(L) L.steps, logs));
t = logs{1}.t(1:n);
ref = logs{1}.pRef(:, 1:n);
plot3(ax, ref(1, :), ref(2, :), ref(3, :), '--', 'Color', [1, 1, 1, 0.8], 'LineWidth', 1.3);
lap = t >= window(1) - 0.6 & t <= window(2) + 0.6;
for i = 2:numel(logs)
    P = logs{i}.p(:, lap);
    plot3(ax, P(1, :), P(2, :), P(3, :), '-', 'Color', [1, 1, 1, 0.5], 'LineWidth', 6);
    plot3(ax, P(1, :), P(2, :), P(3, :), '-', 'Color', S.ctrl(i).color, 'LineWidth', 3);
end
L = logs{end};
k = steepest_bank(L, t, G);
Rb = quadwind.vehicle.quat_to_rot(quadwind.vehicle.euler_to_quat(L.eta(:, k)));
body = quadwind.report.draw_model(ax, model);
for j = 1:numel(body.rotors)
    body.rotors{j}.Matrix = quadwind.report.spin_matrix(body.hubs(:, j), 0.9 * j);
end
body.body.Matrix = quadwind.report.pose_matrix(L.p(:, k), Rb, 2.5);
light(ax, 'Style', 'infinite', 'Position', [0.6, -0.5, 1.1], 'Color', [1, 1, 1]);
light(ax, 'Style', 'infinite', 'Position', [-0.7, 0.4, 0.3], 'Color', 0.4 * [1, 1, 1]);
pad = 0.6;
xl = [min(ref(1, :)) - pad, max(ref(1, :)) + pad];
yl = [min(ref(2, :)) - pad, max(ref(2, :)) + pad];
zPath = mean(ref(3, :));
floorZ = min(ref(3, :)) - 1.3;
axis(ax, 'equal');
xlim(ax, xl);
ylim(ax, yl);
zlim(ax, [floorZ, zPath + 0.5]);
view(ax, [-38, 22]);
camproj(ax, 'perspective');
camtarget(ax, [mean(xl), mean(yl), (floorZ + zPath) / 2]);
camzoom(ax, 1.38);
axis(ax, 'off');
ax.Clipping = 'off';

txt = axes(fig, 'Position', [0.045, 0.07, 0.36, 0.86], 'Color', 'none');
hold(txt, 'on');
axis(txt, 'off');
xlim(txt, [0, 1]);
ylim(txt, [0, 1]);
pale = [0.86, 0.89, 0.93];
text(txt, 0, 1, sprintf('MATLAB simulation, PX4 x500, %g kg payload', payload), 'FontSize', 12, ...
    'Color', pale, 'VerticalAlignment', 'top');
text(txt, 0, 0.92, {'Quadrotor trajectory', 'tracking in wind'}, 'FontSize', 30, ...
    'FontWeight', 'bold', 'Color', [1, 1, 1], 'VerticalAlignment', 'top');
text(txt, 0, 0.6, {'Cascaded PID, LQR and an MPC that knows', ...
    'the motor thrust limits, on fast laps', sprintf('through a %g m/s gust', amp)}, ...
    'FontSize', 15, 'Color', pale, 'VerticalAlignment', 'top');
if all(isfinite(worst))
    headline(txt, S, worst, nStarts, amp, pale);
end
credit = axes(fig, 'Position', [0, 0, 1, 1], 'Color', 'none');
axis(credit, 'off');
xlim(credit, [0, 1]);
ylim(credit, [0, 1]);
text(credit, 0.99, 0.025, 'Photo: Poly Haven (CC0).  x500 model: PX4 (BSD-3).', ...
    'FontSize', 9, 'Color', [0.95, 0.95, 0.93], 'HorizontalAlignment', 'right');
drawnow;
frame = getframe(fig);
img = quadwind.report.resize_image(frame.cdata, hPx, wPx);
imwrite(img, file);
fprintf('saved %s (%d x %d)\n', file, wPx, hPx);
end

function photo_backdrop(fig, file, crop, wPx, hPx)
%PHOTO_BACKDROP  The cropped hilltop photo behind everything, darker towards the left (for
%   the text) and along the bottom edge (for the credit line). crop is [left column, top
%   row, width, height] in pixels of the photo.
img = imread(file);
img = img(crop(2):crop(2) + crop(4) - 1, crop(1):crop(1) + crop(3) - 1, :);
img = double(quadwind.report.resize_image(img, hPx, wPx)) / 255;
x = linspace(0, 1, wPx);
shade = 0.4 + 0.6 * min(1, max(0, (x - 0.1) / 0.5)).^1.3;
y = linspace(0, 1, hPx)';
foot = 1 - 0.35 * max(0, (y - 0.85) / 0.15);
img = img .* reshape(shade, 1, wPx) .* foot;
bg = axes(fig, 'Position', [0, 0, 1, 1]);
image(bg, img);
axis(bg, 'off');
bg.HandleVisibility = 'off';
end

function headline(ax, S, worst, nStarts, amp, pale)
%HEADLINE  The one result shown: the MPC's worst deviation in the gust, the others below.
mpc = 0.45 * S.ctrl(3).color + 0.55 * [1, 1, 1];
number = text(ax, 0, 0.29, sprintf('%.2f m', worst(3)), 'FontSize', 44, ...
    'FontWeight', 'bold', 'Color', mpc);
e = number.Extent;
text(ax, e(1) + e(3) + 0.03, 0.29, {'MPC worst deviation', sprintf('in the %g m/s gust', amp)}, ...
    'FontSize', 15, 'Color', [1, 1, 1]);
text(ax, 0, 0.13, {sprintf('LQR %.2f m, or %.2f m with a better limiter,', worst(2), worst(4)), ...
    sprintf('PID %.2f m (means over %d gust start times)', worst(1), nStarts)}, ...
    'FontSize', 14, 'Color', pale);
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
