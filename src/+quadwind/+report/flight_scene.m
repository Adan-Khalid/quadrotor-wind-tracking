function sc = flight_scene(ax, ref, gustPts, gustDir, opts)
%FLIGHT_SCENE  Shared 3D scene: floor grid, reference path, gust band, wind streaks, lights.
%   sc = quadwind.report.flight_scene(ax, ref, gustPts, gustDir) draws in axes ax the
%   reference path ref (3 x n, m) as a dashed line, the part of it flown during the gust
%   gustPts (3 x m) as a pale band, a floor grid some way below the path carrying the path's
%   shadow, wind streaks across the gust band blowing along gustDir (3 x 1, world), and
%   two lights, and sets an equal-scale perspective view without axes.
%   sc has floorZ (height of the floor), streaks (an hgtransform holding the streaks, to
%   move them) and streakLines (their handles, to fade them).
%   Options (name-value): 'view' [azimuth, elevation] in degrees ([-35, 24]), 'pad' margin
%   around the path in m (1.0), 'floorDrop' floor depth below the path in m (1.6),
%   'streaks' number of wind streaks (12), 'band' (true) whether to draw the gust band.
arguments
    ax
    ref (3, :) double
    gustPts (3, :) double
    gustDir (3, 1) double
    opts.view (1, 2) double = [-35, 24]
    opts.pad (1, 1) double = 1.0
    opts.floorDrop (1, 1) double = 1.6
    opts.streaks (1, 1) double = 12
    opts.band (1, 1) logical = true
end
S = quadwind.report.style();
hold(ax, 'on');
zPath = mean(ref(3, :));
floorZ = min(ref(3, :)) - opts.floorDrop;
xl = [min(ref(1, :)) - opts.pad, max(ref(1, :)) + opts.pad];
yl = [min(ref(2, :)) - opts.pad, max(ref(2, :)) + opts.pad];
patch(ax, 'XData', xl([1, 2, 2, 1]), 'YData', yl([1, 1, 2, 2]), 'ZData', floorZ * ones(1, 4), ...
    'FaceColor', [0.935, 0.94, 0.93], 'EdgeColor', 'none', 'FaceLighting', 'none');
gridStep = 0.5;
for x = ceil(xl(1) / gridStep) * gridStep:gridStep:xl(2)
    plot3(ax, [x, x], yl, floorZ * [1, 1], '-', 'Color', S.grid, 'LineWidth', 0.6);
end
for y = ceil(yl(1) / gridStep) * gridStep:gridStep:yl(2)
    plot3(ax, xl, [y, y], floorZ * [1, 1], '-', 'Color', S.grid, 'LineWidth', 0.6);
end
plot3(ax, ref(1, :), ref(2, :), floorZ + 0.002 + 0 * ref(1, :), '-', ...
    'Color', [0.80, 0.80, 0.78], 'LineWidth', 1.2);
if ~isempty(gustPts) && opts.band
    plot3(ax, gustPts(1, :), gustPts(2, :), gustPts(3, :), '-', 'Color', S.gust, ...
        'LineWidth', 9);
end
plot3(ax, ref(1, :), ref(2, :), ref(3, :), '--', 'Color', S.reference, 'LineWidth', 1.1);

sc.floorZ = floorZ;
sc.streaks = hgtransform('Parent', ax);
sc.streakLines = gobjects(0);
if ~isempty(gustPts) && norm(gustDir) > 0
    sc.streakLines = streaks(sc.streaks, gustPts, gustDir, zPath, opts.streaks);
end
light(ax, 'Style', 'infinite', 'Position', [-0.5, -0.8, 1.2], 'Color', [1, 1, 1]);
light(ax, 'Style', 'infinite', 'Position', [0.8, 0.5, 0.2], 'Color', 0.35 * [1, 1, 1]);
axis(ax, 'equal');
xlim(ax, xl);
ylim(ax, yl);
zlim(ax, [floorZ, zPath + 0.9]);
view(ax, opts.view);
camproj(ax, 'perspective');
axis(ax, 'off');
ax.Clipping = 'off';
end

function h = streaks(parent, gustPts, gustDir, zPath, count)
%STREAKS  Thin wavy lines with arrow heads, spread over the gust band along gustDir.
blue = [0.30, 0.55, 0.85];
d = gustDir / norm(gustDir);
d(3) = 0;
d = d / norm(d);
side = [-d(2); d(1); 0];
centre = mean(gustPts, 2);
centre(3) = zPath;
across = max(abs(side' * (gustPts - centre))) + 0.6;
h = gobjects(count, 1);
s = linspace(0, 0.9, 24);
for i = 1:count
    a = mod(0.618034 * i, 1);
    b = mod(0.381966 * i + 0.2, 1);
    c = mod(0.754878 * i + 0.1, 1);
    start = centre + side * (2 * a - 1) * across + d * (-1.8 + 2.4 * b) + [0; 0; 0.9 * c - 0.45];
    wiggle = 0.035 * sin(2 * pi * s / 0.45 + i);
    P = start + d .* s + [0; 0; 1] .* wiggle;
    tip = P(:, end);
    head = [tip - 0.12 * d + 0.06 * side, tip, tip - 0.12 * d - 0.06 * side];
    x = [P(1, :), NaN, head(1, :), NaN];
    y = [P(2, :), NaN, head(2, :), NaN];
    z = [P(3, :), NaN, head(3, :), NaN];
    h(i) = patch('Parent', parent, 'XData', x, 'YData', y, 'ZData', z, 'FaceColor', 'none', ...
        'EdgeColor', blue, 'EdgeAlpha', 0.55, 'LineWidth', 1.3);
end
end
