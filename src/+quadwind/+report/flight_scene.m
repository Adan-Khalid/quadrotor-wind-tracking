function sc = flight_scene(ax, ref, gustPts, gustDir, ground, opts)
%FLIGHT_SCENE  Shared 3D scene: photographed ground, reference path, gust arrow, lights, camera.
%   sc = quadwind.report.flight_scene(ax, ref, gustPts, gustDir, ground) draws in axes ax
%   the reference path ref (3 x n, m) as a dashed line and, some way below it, the ground
%   photo ground (struct with image, an RGB array, and widthM, the ground width the image
%   covers) at true scale, centred under the path, faded at its edges and carrying the
%   path's track. An arrow labelled 'gust' starts upwind of the part of the path flown
%   during the gust, gustPts (3 x m), and points along gustDir (3 x 1, world); it is
%   hidden until placed with sc.arrow.Matrix = quadwind.report.arrow_matrix(sc, length).
%   Two lights and an equal-scale perspective view without axes, aimed at the middle of
%   the scene.
%   sc has floorZ (height of the ground), arrow (its hgtransform), arrowStart and
%   arrowYaw.
%   Options (name-value): 'view' [azimuth, elevation] in degrees ([-35, 24]), 'zoom' camera
%   zoom (1.12), 'pad' margin around the path in m (0.6), 'floorDrop' ground depth below
%   the path in m (1.3), 'groundPxPerM' resolution the ground photo is resampled to (40
%   pixels per metre, about the screen resolution; the photo is averaged over blocks of
%   pixels first, so the texture does not alias).
arguments
    ax
    ref (3, :) double
    gustPts (3, :) double
    gustDir (3, 1) double
    ground struct
    opts.view (1, 2) double = [-35, 24]
    opts.zoom (1, 1) double = 1.12
    opts.pad (1, 1) double = 0.6
    opts.floorDrop (1, 1) double = 1.3
    opts.groundPxPerM (1, 1) double = 40
end
S = quadwind.report.style();
hold(ax, 'on');
zPath = mean(ref(3, :));
floorZ = min(ref(3, :)) - opts.floorDrop;
xl = [min(ref(1, :)) - opts.pad, max(ref(1, :)) + opts.pad];
yl = [min(ref(2, :)) - opts.pad, max(ref(2, :)) + opts.pad];
ground_photo(ax, ground, xl, yl, floorZ, opts.groundPxPerM);
plot3(ax, ref(1, :), ref(2, :), floorZ + 0.002 + 0 * ref(1, :), '-', ...
    'Color', [0.96, 0.95, 0.9, 0.75], 'LineWidth', 1.2);
plot3(ax, ref(1, :), ref(2, :), ref(3, :), '--', 'Color', S.reference, 'LineWidth', 1.1);

sc.floorZ = floorZ;
[sc.arrow, sc.arrowStart, sc.arrowYaw] = gust_arrow(ax, gustPts, gustDir, zPath);
light(ax, 'Style', 'infinite', 'Position', [-0.5, -0.8, 1.2], 'Color', [1, 1, 1]);
light(ax, 'Style', 'infinite', 'Position', [0.8, 0.5, 0.2], 'Color', 0.35 * [1, 1, 1]);
axis(ax, 'equal');
xlim(ax, xl);
ylim(ax, yl);
zlim(ax, [floorZ, zPath + 0.5]);
view(ax, opts.view);
camproj(ax, 'perspective');
camtarget(ax, [mean(xl), mean(yl), (floorZ + zPath) / 2]);
camzoom(ax, opts.zoom);
axis(ax, 'off');
ax.Clipping = 'off';
end

function ground_photo(ax, ground, xl, yl, z, pxPerM)
%GROUND_PHOTO  The part of the ground photo under [xl] x [yl] at true scale, edges faded.
img = ground.image;
[h, w, ~] = size(img);
perM = w / ground.widthM;
cols = round(w / 2 + (xl - mean(xl)) * perM);
rows = round(h / 2 - (yl([2, 1]) - mean(yl)) * perM);
if cols(1) < 1 || rows(1) < 1 || cols(2) > w || rows(2) > h
    error('quadwind:report:ground', 'the path does not fit on the %.0f m ground photo', ...
        ground.widthM);
end
crop = img(rows(1):rows(2), cols(1):cols(2), :);
k = round(perM / pxPerM);
if k > 1
    crop = box_mean(crop, k);
end
nx = max(2, round(diff(xl) * pxPerM));
ny = max(2, round(diff(yl) * pxPerM));
crop = quadwind.report.resize_image(crop, ny, nx);
% Top image row at the north edge, so the photo is not mirrored.
[X, Y] = meshgrid(xl, yl([2, 1]));
edge = 0.12 * min(nx, ny);
[c, r] = meshgrid(1:nx, 1:ny);
fade = min(min(c - 1, nx - c), min(r - 1, ny - r)) / edge;
alpha = min(1, fade).^1.5;
surface(ax, X, Y, z + 0 * X, 'CData', crop, 'FaceColor', 'texturemap', ...
    'FaceAlpha', 'texturemap', 'AlphaData', alpha, 'AlphaDataMapping', 'none', ...
    'EdgeColor', 'none', 'FaceLighting', 'none');
end

function img = box_mean(img, k)
%BOX_MEAN  Mean over k x k pixels around each pixel, so a photo shrunk by about k times
%   with linear interpolation does not alias into noise.
box = ones(k) / k^2;
out = zeros(size(img));
for c = 1:size(img, 3)
    out(:, :, c) = conv2(double(img(:, :, c)), box, 'same');
end
img = cast(round(out), 'like', img);
end

function [h, start, yaw] = gust_arrow(ax, gustPts, gustDir, zPath)
%GUST_ARROW  A unit arrow along +x under a hidden hgtransform, and where it is placed.
h = hgtransform('Parent', ax, 'Visible', 'off');
start = [0; 0; zPath];
yaw = 0;
if isempty(gustPts) || norm(gustDir(1:2)) == 0
    return
end
d = [gustDir(1:2); 0] / norm(gustDir(1:2));
yaw = atan2(d(2), d(1));
centre = mean(gustPts, 2);
upwind = max(d' * (centre - gustPts));
start = [centre(1:2); zPath] - d * (upwind + 1.6);
blue = [0.16, 0.42, 0.78];
line('Parent', h, 'XData', [0, 0.78], 'YData', [0, 0], 'ZData', [0, 0], 'Color', blue, ...
    'LineWidth', 3);
patch('Parent', h, 'XData', [0.72, 1, 0.72], 'YData', [0.12, 0, -0.12], 'ZData', [0, 0, 0], ...
    'FaceColor', blue, 'EdgeColor', blue, 'FaceLighting', 'none');
text('Parent', h, 'Position', [0, 0, 0.25], 'String', 'gust', 'Color', blue, ...
    'FontWeight', 'bold', 'FontSize', 10, 'HorizontalAlignment', 'left');
end
