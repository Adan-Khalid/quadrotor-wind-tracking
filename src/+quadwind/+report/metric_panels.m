function metric_panels(T, xVar, xLabel, file, titleText, B)
%METRIC_PANELS  Three scores against one swept setting, one line per controller.
%   quadwind.report.metric_panels(T, xVar, xLabel, file, titleText, B) for a table of
%   flights T (one row per controller, setting and seed, with columns controller, xVar,
%   rmse_m, worst_gust_m and sat_share), the name of the swept column, its axis label, the
%   PNG file, a title and the bootstrap settings B (fields resamples, seed). Each point is
%   the mean over the seeds with the 95 % percentile bootstrap interval of that mean (no
%   bar with fewer than two seeds). Points are shifted a little sideways per controller
%   so the bars do not hide each other. Flights that left the path are left out, as in
%   the summary tables.
S = quadwind.report.style();
T = T(~T.diverged, :);
metrics = {'rmse_m', 'worst_gust_m', 'sat_share'};
labels = {'Path error, RMSE (m)', 'Worst deviation in the gust (m)', ...
    'Share of time at a motor limit'};
[fig, tl] = quadwind.report.new_figure(S, 1250, 430, 1, 3);
cleanup = onCleanup(@() close(fig));
xs = unique(T.(xVar));
span = max(xs) - min(xs);
if span == 0
    span = 1;
end
shift = 0.02 * span * [-1, 0, 1];
% The LQR is drawn wide and under the MPC: where the two are equal (no motor limit
% reached) the LQR shows as an orange rim around the MPC's blue line.
width = [1.3, 2.8, 1.2];
marker = {'o', 's', 'o'};
markerSize = [4, 7, 4];
for m = 1:numel(metrics)
    ax = nexttile(tl);
    hold(ax, 'on');
    top = 0;
    for i = 1:numel(S.ctrl)
        sel = strcmp(T.controller, S.ctrl(i).key);
        [mu, lo, hi] = deal(nan(size(xs)));
        for k = 1:numel(xs)
            v = T.(metrics{m})(sel & abs(T.(xVar) - xs(k)) < 1e-9);
            if ~isempty(v)
                [mu(k), lo(k), hi(k)] = quadwind.metrics.paired_ci(v, B.resamples, B.seed);
            end
        end
        top = max([top; mu(:); hi(:)], [], 'omitnan');
        errorbar(ax, xs + shift(i), mu, mu - lo, hi - mu, '-', 'Marker', marker{i}, ...
            'Color', S.ctrl(i).color, 'MarkerFaceColor', S.ctrl(i).color, ...
            'MarkerSize', markerSize(i), 'LineWidth', width(i), 'CapSize', 4, ...
            'DisplayName', S.ctrl(i).label);
    end
    if strcmp(metrics{m}, 'sat_share')
        ylim(ax, [0, max(0.05, 1.15 * top)]);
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
