function info = animate_flights(logs, W, file, V, opts)
%ANIMATE_FLIGHTS  Animated GIF: three drones on the figure of eight with motor thrust bars.
%   info = quadwind.report.animate_flights(logs, W, file, V) for the three flight logs
%   (quadwind.sim.fly, in the order of quadwind.report.style's controllers) flown through
%   the wind field W, the GIF file and the vehicle V. Left: the reference in 3D, each drone
%   drawn from its flown position and attitude (arms enlarged for visibility) with a 3 s
%   trail, and an arrow while the gust blows. Right: the thrust of each motor as a share of
%   its limit, red while its command is at a limit.
%   Options (name-value): 'frameStep' simulated seconds per frame (0.2), 'delay' seconds
%   per frame on playback (0.1, so twice real time), 'height' and 'width' of the GIF in
%   pixels (450, 880), 'maxBytes' (8e6): if the file is larger the frame step is doubled
%   and the GIF written again. info has the frame count, frame step and file size.
arguments
    logs cell
    W struct
    file
    V struct
    opts.frameStep (1, 1) double = 0.2
    opts.delay (1, 1) double = 0.1
    opts.height (1, 1) double = 450
    opts.width (1, 1) double = 880
    opts.maxBytes (1, 1) double = 8e6
end
file = char(file);
folder = fileparts(file);
if ~isempty(folder) && ~isfolder(folder)
    mkdir(folder);
end
step = opts.frameStep;
for attempt = 1:3
    nFrames = write_gif(logs, W, file, V, step, opts);
    d = dir(file);
    bytes = d.bytes;
    if bytes <= opts.maxBytes
        break
    end
    fprintf('GIF is %.1f MB, writing it again with half the frames\n', bytes / 1e6);
    step = 2 * step;
    opts.delay = 2 * opts.delay;
end
info = struct('frames', nFrames, 'frame_step_s', step, 'delay_s', opts.delay, 'bytes', bytes);
fprintf('saved %s (%d frames, %.1f MB)\n', file, nFrames, bytes / 1e6);
end

function nFrames = write_gif(logs, W, file, V, step, opts)
S = quadwind.report.style();
map = quadwind.report.gif_palette(S);
fig = figure('WindowStyle', 'normal', 'Units', 'pixels', 'Color', S.surface, ...
    'Position', [20, 20, opts.width, opts.height]);
cleanup = onCleanup(@() close(fig));
ax = axes(fig, 'Position', [0.08, 0.10, 0.55, 0.74]);
hold(ax, 'on');
ref = logs{1}.pRef;
plot3(ax, ref(1, :), ref(2, :), ref(3, :), '--', 'Color', S.reference, 'LineWidth', 1);
axis(ax, 'equal');
pad = 1.2;
xlim(ax, [min(ref(1, :)) - pad, max(ref(1, :)) + pad]);
ylim(ax, [min(ref(2, :)) - pad, max(ref(2, :)) + pad]);
zlim(ax, mean(ref(3, :)) + [-1.2, 1.2]);
view(ax, -32, 30);
quadwind.report.style_axes(ax, S);
ax.ZColor = S.tick;
xlabel(ax, 'East (m)');
ylabel(ax, 'North (m)');
zlabel(ax, 'Up (m)');
n = numel(logs);
[trail, arms, hub] = deal(gobjects(n, 1));
for i = 1:n
    c = S.ctrl(i).color;
    trail(i) = plot3(ax, NaN, NaN, NaN, '-', 'Color', c, 'LineWidth', 1.2);
    arms(i) = plot3(ax, NaN, NaN, NaN, '-', 'Color', c, 'LineWidth', 2.4);
    hub(i) = plot3(ax, NaN, NaN, NaN, 'o', 'Color', c, 'MarkerFaceColor', c, 'MarkerSize', 4);
end
lg = legend(ax, trail, {S.ctrl(1:n).label}, 'Orientation', 'horizontal', ...
    'AutoUpdate', 'off', 'TextColor', S.text, 'Color', S.surface, 'EdgeColor', S.grid);
lg.Position(1:2) = [0.08, 0.93];
x0 = [min(ref(1, :)) - 0.8; min(ref(2, :)) - 0.8; max(ref(3, :)) + 0.8];
arrow = quiver3(ax, x0(1), x0(2), x0(3), 0, 0, 0, 0, 'Color', S.text, 'LineWidth', 2, ...
    'MaxHeadSize', 0.8, 'Visible', 'off', 'HandleVisibility', 'off');
arrowText = text(ax, x0(1), x0(2), x0(3) + 0.35, '', 'Color', S.text, ...
    'FontSize', S.font - 1);
stamp = title(ax, '', 'Color', S.text, 'FontSize', S.font);

axB = axes(fig, 'Position', [0.69, 0.16, 0.29, 0.66]);
hold(axB, 'on');
xb = [1:4, 6:9, 11:14];
xb = xb(1:4 * n);
bars = bar(axB, xb, zeros(size(xb)), 0.8, 'FaceColor', 'flat', 'EdgeColor', 'none');
base = zeros(numel(xb), 3);
for i = 1:n
    base(4 * (i - 1) + (1:4), :) = repmat(S.ctrl(i).color, 4, 1);
end
bars.CData = base;
yline(axB, 1, '-', 'Limit', 'Color', S.limit, 'LineWidth', 1.2, ...
    'LabelHorizontalAlignment', 'left');
ylim(axB, [0, 1.15]);
xlim(axB, [0, max(xb) + 1]);
xticks(axB, 2.5 + 5 * (0:n - 1));
xticklabels(axB, {'PID', 'LQR', 'MPC'});
ylabel(axB, 'Motor thrust / limit');
quadwind.report.style_axes(axB, S);
title(axB, 'Four motors each', 'Color', S.text, 'FontSize', S.font - 1);

t = logs{1}.t;
Ts = t(2) - t(1);
nSteps = min(cellfun(@(L) L.steps, logs));
stride = max(1, round(step / Ts));
frames = 1:stride:nSteps;
trailSteps = round(3 / Ts);
arm = 3 * V.rotorPos';
tol = 1e-3 * V.fMax;
for f = 1:numel(frames)
    k = frames(f);
    share = zeros(1, numel(xb));
    colours = base;
    for i = 1:n
        L = logs{i};
        p = L.p(:, k);
        Rb = quadwind.vehicle.quat_to_rot(quadwind.vehicle.euler_to_quat(L.eta(:, k)));
        tips = p + Rb * arm;
        xyz = nan(3, 12);
        for j = 1:4
            xyz(:, 3 * j - 2) = p;
            xyz(:, 3 * j - 1) = tips(:, j);
        end
        set(arms(i), 'XData', xyz(1, :), 'YData', xyz(2, :), 'ZData', xyz(3, :));
        set(hub(i), 'XData', p(1), 'YData', p(2), 'ZData', p(3));
        span = max(1, k - trailSteps):k;
        set(trail(i), 'XData', L.p(1, span), 'YData', L.p(2, span), 'ZData', L.p(3, span));
        rows = 4 * (i - 1) + (1:4);
        share(rows) = V.kf * L.omega(:, k)'.^2 / V.fMax;
        atLimit = L.fCmd(:, k)' >= V.fMax - tol | L.fCmd(:, k)' <= tol;
        colours(rows(atLimit), :) = repmat(S.limit, sum(atLimit), 1);
    end
    bars.YData = share;
    bars.CData = colours;
    g = quadwind.wind.gust(t(k), W.gust);
    if g > 0.3
        len = 0.22 * g;
        set(arrow, 'UData', len * W.gustDir(1), 'VData', len * W.gustDir(2), 'WData', 0, ...
            'Visible', 'on');
        arrowText.String = sprintf('Gust %.1f m/s', g);
    else
        arrow.Visible = 'off';
        arrowText.String = '';
    end
    stamp.String = sprintf('t = %4.1f s', t(k));
    drawnow;
    frame = getframe(fig);
    img = frame.cdata;
    img = quadwind.report.resize_image(img, opts.height, opts.width);
    ind = rgb2ind(img, map, 'nodither');
    if f == 1
        imwrite(ind, map, file, 'gif', 'LoopCount', Inf, 'DelayTime', opts.delay);
    else
        imwrite(ind, map, file, 'gif', 'WriteMode', 'append', 'DelayTime', opts.delay);
    end
end
nFrames = numel(frames);
end
