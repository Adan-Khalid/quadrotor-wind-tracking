function plot_flights(logs, file, titleText, gustWindow, fMax, opts)
%PLOT_FLIGHTS  Top view of the flown paths and the most loaded motor's thrust over time.
%   quadwind.report.plot_flights(logs, file, titleText, gustWindow, fMax) for a cell array
%   of flight logs (quadwind.sim.fly) in the order of quadwind.report.style's controllers,
%   the PNG file, a title, the gust window [start, end] in s ([] for none) and the thrust
%   limit per motor (N). Left: reference and paths seen from above. Right: largest motor
%   command against time with the limit line.
%   Options (name-value): 'gustDir' (3 x 1, world) marks the part of the reference flown
%   during the gust window with a pale band and draws an arrow in the gust's direction,
%   labelled 'gustLabel'.
arguments
    logs cell
    file
    titleText
    gustWindow
    fMax (1, 1) double
    opts.gustDir double = []
    opts.gustLabel char = ''
end
S = quadwind.report.style();
[fig, tl] = quadwind.report.new_figure(S, 1100, 440, 1, 2);
cleanup = onCleanup(@() close(fig));

ax1 = nexttile(tl);
hold(ax1, 'on');
ref = logs{1}.pRef;
if ~isempty(opts.gustDir) && ~isempty(gustWindow)
    in = logs{1}.t >= gustWindow(1) & logs{1}.t <= gustWindow(2);
    plot(ax1, ref(1, in), ref(2, in), '-', 'Color', S.gust, 'LineWidth', 10, ...
        'DisplayName', 'Path flown during the gust');
end
plot(ax1, ref(1, :), ref(2, :), '--', 'Color', S.reference, 'LineWidth', 1.2, ...
    'DisplayName', 'Reference');
for i = 1:numel(logs)
    n = logs{i}.steps;
    plot(ax1, logs{i}.p(1, 1:n), logs{i}.p(2, 1:n), 'Color', S.ctrl(i).color, ...
        'LineWidth', 1.4, 'DisplayName', S.ctrl(i).label);
end
% The limit line is in the right panel; its legend entry sits with the others, so no label
% is drawn on the line where the thrust curves cross it.
plot(ax1, NaN, NaN, '-', 'Color', S.limit, 'LineWidth', 1.2, 'DisplayName', 'Motor limit');
if ~isempty(opts.gustDir)
    d = opts.gustDir(1:2) / max(norm(opts.gustDir(1:2)), eps);
    x0 = min(ref(1, :));
    y0 = min(ref(2, :)) - 1.5;
    quiver(ax1, x0, y0, 1.1 * d(1), 1.1 * d(2), 0, 'Color', S.text, 'LineWidth', 1.6, ...
        'MaxHeadSize', 0.9, 'HandleVisibility', 'off');
    text(ax1, x0 + 0.3, y0 + 0.55, opts.gustLabel, 'Color', S.text, 'FontSize', S.font - 1, ...
        'HorizontalAlignment', 'left', 'VerticalAlignment', 'middle');
end
axis(ax1, 'equal');
xlabel(ax1, 'East (m)');
ylabel(ax1, 'North (m)');
quadwind.report.style_axes(ax1, S);
legend(ax1, 'Location', 'southoutside', 'NumColumns', 2, 'TextColor', S.text, ...
    'Color', S.surface, 'EdgeColor', S.grid);

ax2 = nexttile(tl);
hold(ax2, 'on');
top = cellfun(@(L) max(L.fCmd(:, 1:L.steps), [], 1), logs, 'UniformOutput', false);
top = [top{:}];
yl = [0.9 * min(top), min(2 * fMax, max(1.15 * fMax, 1.05 * max(top)))];
if ~isempty(gustWindow)
    patch(ax2, gustWindow([1, 2, 2, 1]), yl([1, 1, 2, 2]), S.gust, 'EdgeColor', 'none', ...
        'DisplayName', 'Gust window');
end
for i = 1:numel(logs)
    n = logs{i}.steps;
    plot(ax2, logs{i}.t(1:n), max(logs{i}.fCmd(:, 1:n), [], 1), 'Color', S.ctrl(i).color, ...
        'LineWidth', 1.1, 'DisplayName', S.ctrl(i).label);
end
yline(ax2, fMax, '-', 'Color', S.limit, 'LineWidth', 1.2, 'HandleVisibility', 'off');
xlabel(ax2, 'Time (s)');
ylabel(ax2, 'Largest motor command (N)');
ylim(ax2, yl);
quadwind.report.style_axes(ax2, S);
title(tl, titleText, 'Color', S.text, 'FontSize', S.font + 1);
quadwind.report.save_figure(fig, file, S.dpi);
end
