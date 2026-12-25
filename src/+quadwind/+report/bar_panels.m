function bar_panels(items, file, titleText, B)
%BAR_PANELS  Mean scores of a few flight groups as bars with 95 % bootstrap intervals.
%   quadwind.report.bar_panels(items, file, titleText, B) for a struct array items with
%   fields name (bar label), color (RGB), alpha (fill opacity) and T (table of flights with
%   columns rmse_m, worst_gust_m and sat_share), the PNG file, a title and the bootstrap
%   settings B (fields resamples, seed). One panel per score. Flights that left the path
%   are left out, as in the summary tables.
S = quadwind.report.style();
metrics = {'worst_gust_m', 'rmse_m', 'sat_share'};
labels = {'Worst deviation in the gust (m)', 'Path error, RMSE (m)', ...
    'Share of time at a motor limit'};
[fig, tl] = quadwind.report.new_figure(S, 1250, 440, 1, 3);
cleanup = onCleanup(@() close(fig));
n = numel(items);
for m = 1:numel(metrics)
    ax = nexttile(tl);
    hold(ax, 'on');
    for j = 1:n
        d = items(j).T;
        v = d.(metrics{m})(~d.diverged);
        if isempty(v)
            continue
        end
        [mu, lo, hi] = quadwind.metrics.paired_ci(v, B.resamples, B.seed);
        bar(ax, j, mu, 0.7, 'FaceColor', items(j).color, 'FaceAlpha', items(j).alpha, ...
            'EdgeColor', items(j).color, 'LineWidth', 1);
        errorbar(ax, j, mu, mu - lo, hi - mu, 'Color', S.text, 'LineStyle', 'none', ...
            'CapSize', 5, 'LineWidth', 1);
    end
    xticks(ax, 1:n);
    xticklabels(ax, {items.name});
    xtickangle(ax, 30);
    xlim(ax, [0.4, n + 0.6]);
    ylabel(ax, labels{m});
    quadwind.report.style_axes(ax, S);
end
title(tl, titleText, 'Color', S.text, 'FontSize', S.font + 1);
quadwind.report.save_figure(fig, file, S.dpi);
end
