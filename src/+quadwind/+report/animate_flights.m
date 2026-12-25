function info = animate_flights(logs, W, file, V, opts)
%ANIMATE_FLIGHTS  Animated GIF: the three controllers side by side, flying through the gust.
%   info = quadwind.report.animate_flights(logs, W, file, V) for the three flight logs
%   (quadwind.sim.fly, in the order of quadwind.report.style's controllers) flown through
%   the wind field W, the GIF file and the vehicle V. One 3D view per controller, all with
%   the same camera: the reference path, the part flown during the gust, wind streaks while
%   it blows, and the drone drawn from its flown position and attitude (a shaded model,
%   quadwind.report.draw_quadrotor, enlarged so it can be seen) with its shadow and a 2.5 s
%   trail. Above each view, the controller and its live position error; below it, the
%   thrust of each motor as a share of its limit, red while its command is at a limit.
%   A timeline at the top marks the gust and the time.
%   Options (name-value): 'frameStep' simulated seconds per frame (0.2), 'delay' seconds
%   per frame on playback (0.1, so twice real time), 'height' and 'width' of the GIF in
%   pixels (520, 960), 'scale' drawing scale of the drones (3), 'maxBytes' (8e6): if
%   the file is larger the frame step and the delay are doubled and the GIF written again.
%   info has the frame count, frame step, delay and file size.
arguments
    logs cell
    W struct
    file
    V struct
    opts.frameStep (1, 1) double = 0.2
    opts.delay (1, 1) double = 0.1
    opts.height (1, 1) double = 520
    opts.width (1, 1) double = 960
    opts.scale (1, 1) double = 3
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
    'Position', [20, 20, opts.width, opts.height], 'Renderer', 'opengl');
cleanup = onCleanup(@() close(fig));
warned = warning('off', 'MATLAB:hg:DiceyTransformMatrix');
restore = onCleanup(@() warning(warned));
n = numel(logs);
t = logs{1}.t;
Ts = t(2) - t(1);
nSteps = min(cellfun(@(L) L.steps, logs));
ref = logs{1}.pRef(:, 1:nSteps);
g = zeros(1, nSteps);
for k = 1:nSteps
    g(k) = quadwind.wind.gust(t(k), W.gust);
end
gMax = max([g, eps]);
inGust = g > 0.02 * gMax;

[timeText, gustText, marker] = timeline(fig, S, t(1:nSteps), inGust);
[body, shadow, trail, errText, bars, sc] = deal(cell(1, n));
xb = 1:4;
for i = 1:n
    left = 0.005 + (i - 1) * 0.333;
    ax = axes(fig, 'Position', [left, 0.25, 0.325, 0.6]);
    sc{i} = quadwind.report.flight_scene(ax, ref, ref(:, inGust), W.gustDir, 'streaks', 10, ...
        'view', [-50, 30]);
    c = S.ctrl(i).color;
    trail{i} = plot3(ax, NaN, NaN, NaN, '-', 'Color', c, 'LineWidth', 2.2);
    shadow{i} = quadwind.report.draw_quadrotor(ax, V, c, 'shadow', true, 'detail', 14);
    body{i} = quadwind.report.draw_quadrotor(ax, V, c, 'detail', 14);
    axL = axes(fig, 'Position', [left, 0.82, 0.325, 0.07]);
    axis(axL, 'off');
    xlim(axL, [0, 1]);
    ylim(axL, [0, 1]);
    text(axL, 0.5, 0.78, S.ctrl(i).label, 'Color', c, 'FontSize', S.font + 3, ...
        'FontWeight', 'bold', 'HorizontalAlignment', 'center');
    errText{i} = text(axL, 0.5, 0.12, '', 'Color', S.tick, 'FontSize', S.font + 1, ...
        'HorizontalAlignment', 'center');
    axB = axes(fig, 'Position', [left + 0.075, 0.06, 0.2, 0.17]);
    hold(axB, 'on');
    bars{i} = bar(axB, xb, zeros(1, 4), 0.7, 'FaceColor', 'flat', 'EdgeColor', 'none');
    bars{i}.CData = repmat(c, 4, 1);
    yline(axB, 1, '-', 'Color', S.limit, 'LineWidth', 1.2);
    ylim(axB, [0, 1.15]);
    xlim(axB, [0.3, 4.7]);
    xticks(axB, xb);
    xticklabels(axB, {'1', '2', '3', '4'});
    yticks(axB, [0, 0.5, 1]);
    quadwind.report.style_axes(axB, S);
    if i == 1
        ylabel(axB, {'Motor thrust', '/ limit'});
    end
    xlabel(axB, 'Motor');
end

stride = max(1, round(step / Ts));
frames = 1:stride:nSteps;
trailSteps = round(2.5 / Ts);
tol = 1e-3 * V.fMax;
for f = 1:numel(frames)
    k = frames(f);
    for i = 1:n
        L = logs{i};
        p = L.p(:, k);
        Rb = quadwind.vehicle.quat_to_rot(quadwind.vehicle.euler_to_quat(L.eta(:, k)));
        body{i}.Matrix = quadwind.report.pose_matrix(p, Rb, opts.scale);
        shadow{i}.Matrix = quadwind.report.pose_matrix(p, Rb, opts.scale, sc{i}.floorZ + 0.003);
        span = max(1, k - trailSteps):k;
        set(trail{i}, 'XData', L.p(1, span), 'YData', L.p(2, span), 'ZData', L.p(3, span));
        errText{i}.String = sprintf('position error %.2f m', norm(p - L.pRef(:, k)));
        colours = repmat(S.ctrl(i).color, 4, 1);
        atLimit = L.fCmd(:, k)' >= V.fMax - tol | L.fCmd(:, k)' <= tol;
        colours(atLimit, :) = repmat(S.limit, sum(atLimit), 1);
        bars{i}.YData = V.kf * L.omega(:, k)'.^2 / V.fMax;
        bars{i}.CData = colours;
        alpha = 0.65 * g(k) / gMax;
        set(sc{i}.streakLines, 'EdgeAlpha', max(alpha, 0), 'Visible', on_off(alpha > 0.03));
        sc{i}.streaks.Matrix = makehgtform('translate', W.gustDir * mod(0.8 * t(k), 0.6));
    end
    marker.XData = t(k);
    timeText.String = sprintf('t = %4.1f s', t(k));
    gustText.String = sprintf('gust %3.1f m/s', g(k));
    drawnow;
    frame = getframe(fig);
    img = quadwind.report.resize_image(frame.cdata, opts.height, opts.width);
    ind = rgb2ind(img, map, 'nodither');
    if f == 1
        imwrite(ind, map, file, 'gif', 'LoopCount', Inf, 'DelayTime', opts.delay);
    else
        imwrite(ind, map, file, 'gif', 'WriteMode', 'append', 'DelayTime', opts.delay);
    end
end
nFrames = numel(frames);
end

function [timeText, gustText, marker] = timeline(fig, S, t, inGust)
%TIMELINE  Time axis across the top with the gust window shaded and a moving marker.
axT = axes(fig, 'Position', [0.16, 0.925, 0.62, 0.04]);
hold(axT, 'on');
axis(axT, 'off');
xlim(axT, [0, t(end)]);
ylim(axT, [0, 1]);
tOn = t(find(inGust, 1, 'first'));
tOff = t(find(inGust, 1, 'last'));
if ~isempty(tOn)
    patch(axT, [tOn, tOff, tOff, tOn], [0.1, 0.1, 0.9, 0.9], S.gust, 'EdgeColor', 'none');
    text(axT, (tOn + tOff) / 2, 0.5, 'gust', 'Color', S.tick, 'FontSize', S.font - 1, ...
        'HorizontalAlignment', 'center');
end
plot(axT, [0, t(end)], [0.5, 0.5], '-', 'Color', S.muted, 'LineWidth', 1.2);
marker = plot(axT, 0, 0.5, 'o', 'MarkerSize', 8, 'MarkerFaceColor', S.text, ...
    'MarkerEdgeColor', S.surface);
timeText = text(axT, -0.02 * t(end), 0.5, '', 'Color', S.text, ...
    'FontSize', S.font + 2, 'HorizontalAlignment', 'right', 'FontWeight', 'bold');
gustText = text(axT, 1.02 * t(end), 0.5, '', 'Color', S.text, ...
    'FontSize', S.font + 2, 'HorizontalAlignment', 'left');
end

function s = on_off(tf)
s = 'off';
if tf
    s = 'on';
end
end
