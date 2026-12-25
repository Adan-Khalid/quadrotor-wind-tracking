function pair_panels(P, xVar, xLabel, file, titleText)
%PAIR_PANELS  The MPC's paired differences against one swept setting, with 95 % intervals.
%   quadwind.report.pair_panels(P, xVar, xLabel, file, titleText) for a table written by
%   paired_table (columns xVar, a, b, metric, mean_diff_a_minus_b, ci95_low, ci95_high),
%   the swept column, its axis label, the PNG file and a title. Two panels (worst deviation
%   in the gust, path error), each with MPC minus LQR and MPC minus PID and a zero line:
%   an interval wholly below zero means the MPC did better on the same seeds.
S = quadwind.report.style();
metrics = {'worst_gust_m', 'rmse_m'};
labels = {'Worst deviation in the gust, MPC minus other (m)', ...
    'Path error RMSE, MPC minus other (m)'};
x = P.(xVar);
if iscell(x) || isstring(x)
    x = str2double(x);
end
[fig, tl] = quadwind.report.new_figure(S, 1000, 430, 1, 2);
cleanup = onCleanup(@() close(fig));
others = {'lqr', 'pid'};
span = max(x) - min(x);
if isempty(span) || span == 0
    span = 1;
end
for m = 1:numel(metrics)
    ax = nexttile(tl);
    hold(ax, 'on');
    yline(ax, 0, '-', 'Color', S.muted, 'LineWidth', 1, 'HandleVisibility', 'off');
    for j = 1:numel(others)
        sel = strcmp(P.a, 'mpc') & strcmp(P.b, others{j}) & strcmp(P.metric, metrics{m});
        [xs, order] = sort(x(sel));
        d = P.mean_diff_a_minus_b(sel);
        lo = P.ci95_low(sel);
        hi = P.ci95_high(sel);
        d = d(order);
        lo = lo(order);
        hi = hi(order);
        c = S.ctrl(strcmp({S.ctrl.key}, others{j}));
        errorbar(ax, xs + (j - 1.5) * 0.015 * span, d, d - lo, hi - d, 'o-', ...
            'Color', c.color, 'MarkerFaceColor', c.color, 'MarkerSize', 4, ...
            'LineWidth', 1.3, 'CapSize', 4, 'DisplayName', ['MPC minus ', c.label]);
    end
    xlabel(ax, xLabel);
    ylabel(ax, labels{m});
    quadwind.report.style_axes(ax, S);
    if m == 1
        lg = legend(ax, 'Orientation', 'horizontal', 'TextColor', S.text, ...
            'Color', S.surface, 'EdgeColor', S.grid);
        lg.Layout.Tile = 'south';
    end
end
title(tl, titleText, 'Color', S.text, 'FontSize', S.font + 1);
quadwind.report.save_figure(fig, file, S.dpi);
end
