function row = score_row(key, log, F)
%SCORE_ROW  One CSV row for a flown flight: its key fields followed by the standard scores.
%   row = score_row(key, log, F) with a struct of key fields (controller, seed, setting),
%   the flight log and the setup F (scoring start and gust window).
s = quadwind.metrics.score(log, F.scoreFrom, F.gustWindow);
row = key;
row.rmse_m = s.rmse;
row.worst_gust_m = s.worstGust;
row.max_error_m = s.maxError;
row.sat_share = s.satShare;
row.clip_share = s.clipShare;
row.qp_failures = s.qpFailures;
row.peak_motor_share = s.peakShare;
row.qp_share = s.qpShare;
row.compute_median_us = s.computeMedian * 1e6;
row.compute_p99_us = s.computeP99 * 1e6;
row.diverged = s.diverged;
end
