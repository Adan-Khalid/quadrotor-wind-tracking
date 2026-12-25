function map = gif_palette(S)
%GIF_PALETTE  A fixed colour map of at most 256 colours for the animated GIF.
%   map = quadwind.report.gif_palette(S) holds the style's own colours exactly, a light
%   and dark ramp of each controller colour and of the wind, gust and carbon colours (so
%   the shaded 3D models keep their tone), a 5 x 5 x 5 colour cube and a grey ramp. Every
%   frame is mapped to the same palette, so a colour does not flicker from frame to frame.
named = [S.surface; S.text; S.tick; S.muted; S.grid; S.limit; S.gust; vertcat(S.ctrl.color)];
bases = [vertcat(S.ctrl.color); 0.30, 0.55, 0.85; S.gust; 0.16, 0.16, 0.17; 0.58, 0.59, 0.62];
ramps = zeros(0, 3);
for i = 1:size(bases, 1)
    dark = bases(i, :) .* linspace(0.35, 0.9, 5)';
    light = bases(i, :) + (1 - bases(i, :)) .* linspace(0.2, 0.85, 5)';
    ramps = [ramps; dark; light]; %#ok<AGROW>
end
lv = (0:4) / 4;
[r, g, b] = ndgrid(lv, lv, lv);
cube = [r(:), g(:), b(:)];
base = unique([named; ramps; cube], 'rows', 'stable');
nGrey = 256 - size(base, 1);
greys = repmat(linspace(0.04, 0.98, nGrey)', 1, 3);
map = unique([base; greys], 'rows', 'stable');
end
