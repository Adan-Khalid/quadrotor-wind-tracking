function [lo, hi] = share_ci(count, n)
%SHARE_CI  95 % Wilson score interval for a share, count of n independent trials.
%   [lo, hi] = quadwind.metrics.share_ci(count, n). It stays sensible when count is 0,
%   where the interval's upper end says how rare the event could still be. Base MATLAB only.
z = 1.959963984540054;
p = count / n;
centre = (p + z^2 / (2 * n)) / (1 + z^2 / n);
half = z / (1 + z^2 / n) * sqrt(p * (1 - p) / n + z^2 / (4 * n^2));
lo = max(0, centre - half);
hi = min(1, centre + half);
end
