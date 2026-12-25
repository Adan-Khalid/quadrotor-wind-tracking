function map = gif_palette(S)
%GIF_PALETTE  A fixed colour map of at most 256 colours for the animated GIF.
%   map = quadwind.report.gif_palette(S) holds the style's own colours exactly, a 6 x 6 x 6
%   colour cube and a grey ramp. Every frame is mapped to the same palette, so a colour
%   does not flicker from frame to frame.
named = [S.surface; S.text; S.tick; S.muted; S.grid; S.limit; S.gust; vertcat(S.ctrl.color)];
lv = (0:5) / 5;
[r, g, b] = ndgrid(lv, lv, lv);
cube = [r(:), g(:), b(:)];
nGrey = 256 - size(cube, 1) - size(named, 1);
greys = repmat(linspace(0.04, 0.96, nGrey)', 1, 3);
map = unique([named; cube; greys], 'rows', 'stable');
end
