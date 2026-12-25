function S = style()
%STYLE  One style for every figure: surface, text and grid colours, one colour per controller.
%   S = quadwind.report.style() returns an off-white surface with a quiet grid, so the PNGs
%   read on light and dark pages, the saving resolution (150 dpi) and S.ctrl, one entry per
%   controller with key, label and colour. Colours were picked to stay apart for common
%   colour-vision deficiencies (blue, orange, dark grey).
S.surface = hex('#fcfcfb');
S.text = hex('#0b0b0b');
S.tick = hex('#52514e');
S.muted = hex('#898781');
S.grid = hex('#e1e0d9');
S.reference = hex('#898781');
S.limit = hex('#e34948');
S.gust = hex('#f2e6c9');
S.dpi = 150;
S.font = 11;
S.ctrl = struct('key', {'pid', 'lqr', 'mpc'}, ...
    'label', {'Cascaded PID', 'LQR', 'MPC with motor limits'}, ...
    'color', {hex('#52514e'), hex('#eb6834'), hex('#2a78d6')}, ...
    'ls', {'-', '-', '-'});
end

function c = hex(s)
c = sscanf(s(2:end), '%2x%2x%2x', [1, 3]) / 255;
end
