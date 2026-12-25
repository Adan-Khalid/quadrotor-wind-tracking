function s = score(log, scoreFrom, gustWindow)
%SCORE  The four scores of one flight (docs/DECISIONS.md D11).
%   s = quadwind.metrics.score(log, scoreFrom, gustWindow) for a flight log from
%   quadwind.sim.fly, the time (s) from which tracking is scored (the end of the start
%   ramp) and the gust window [start, end] (s) for the worst deviation. Fields:
%     rmse          3D position RMSE from scoreFrom on (m)
%     worstGust     largest 3D position error inside the gust window (m)
%     satShare      share of control steps with a motor command at a limit (from scoreFrom
%                   on; an MPC that plans along a limit counts too)
%     clipShare     share of control steps where a command outside the limits was cut
%                   (from scoreFrom on; zero for an MPC whose plan was solved)
%     qpFailures    control steps where quadprog returned no solution
%     computeMedian, computeP99   controller time per step (s)
%     qpShare       share of steps where the MPC called quadprog
%     peakShare     largest motor command over the flight, as a share of f_max
%     maxError      largest 3D position error from scoreFrom on (m)
%     diverged      the flight was stopped because it left the path
n = log.steps;
t = log.t(1:n);
err = vecnorm(log.p(:, 1:n) - log.pRef(:, 1:n));
scored = t >= scoreFrom;
inGust = t >= gustWindow(1) & t <= gustWindow(2);
s.rmse = sqrt(mean(err(scored).^2));
s.worstGust = max([err(inGust), NaN]);
s.satShare = mean(log.sat(scored));
s.clipShare = mean(log.clip(scored));
s.qpFailures = sum(log.qpFail(1:n));
c = log.compute(1:n);
s.computeMedian = median(c);
s.computeP99 = quantile_sorted(sort(c), 0.99);
s.qpShare = mean(log.qp(1:n));
s.peakShare = max(log.fCmd(:, 1:n), [], 'all') / log.fMax;
s.maxError = max(err(scored));
s.diverged = log.diverged;
end

function v = quantile_sorted(x, p)
%QUANTILE_SORTED  Quantile of sorted data by linear interpolation (base MATLAB only).
n = numel(x);
pos = 1 + (n - 1) * p;
lo = floor(pos);
hi = min(lo + 1, n);
v = x(lo) + (pos - lo) * (x(hi) - x(lo));
end
