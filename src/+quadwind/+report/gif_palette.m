function map = gif_palette(S, extra)
%GIF_PALETTE  A fixed colour map of at most 256 colours for the animated GIF.
%   map = quadwind.report.gif_palette(S) holds the style's own colours exactly, a light
%   and dark ramp of each controller colour and of the wind, gust and carbon colours (so
%   the shaded 3D models keep their tone), a grey ramp and a 5 x 5 x 5 colour cube.
%   map = quadwind.report.gif_palette(S, extra) also keeps the colours extra (k x 3, in
%   [0, 1]), for example the main colours of the first frame with its ground photo; the
%   cube is cut where the map would pass 256 colours. Every frame is mapped to the same
%   palette, so a colour does not flicker from frame to frame.
arguments
    S struct
    extra (:, 3) double = zeros(0, 3)
end
named = [S.surface; S.text; S.tick; S.muted; S.grid; S.limit; S.gust; vertcat(S.ctrl.color)];
bases = [vertcat(S.ctrl.color); 0.16, 0.42, 0.78; S.gust; 0.16, 0.16, 0.17; 0.58, 0.59, 0.62];
ramps = zeros(0, 3);
for i = 1:size(bases, 1)
    dark = bases(i, :) .* linspace(0.35, 0.9, 5)';
    pale = bases(i, :) + (1 - bases(i, :)) .* linspace(0.2, 0.85, 5)';
    ramps = [ramps; dark; pale]; %#ok<AGROW>
end
greys = repmat(linspace(0.04, 0.98, 24)', 1, 3);
lv = (0:4) / 4;
[r, g, b] = ndgrid(lv, lv, lv);
cube = [r(:), g(:), b(:)];
map = unique([named; min(max(extra, 0), 1); ramps; greys; cube], 'rows', 'stable');
map = map(1:min(256, size(map, 1)), :);
end
