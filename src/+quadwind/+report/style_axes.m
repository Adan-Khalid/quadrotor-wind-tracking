function style_axes(ax, S)
%STYLE_AXES  Apply the figure style to one axes.
set(ax, 'Color', S.surface, 'XColor', S.tick, 'YColor', S.tick, 'GridColor', S.grid, ...
    'GridAlpha', 1, 'FontSize', S.font, 'Box', 'off', 'TickDir', 'out');
grid(ax, 'on');
ax.Title.Color = S.text;
ax.XLabel.Color = S.text;
ax.YLabel.Color = S.text;
end
