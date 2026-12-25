function [meanDiff, lo, hi, n] = paired_ci(d, nBoot, seed)
%PAIRED_CI  Mean of paired differences and its 95 % percentile bootstrap interval.
%   [meanDiff, lo, hi, n] = quadwind.metrics.paired_ci(d, nBoot, seed) for the per-seed
%   differences d (same turbulence seed flown by both controllers), resampling the seeds
%   nBoot times with a fixed random stream. Values that are not finite are dropped; n is
%   the number used. Base MATLAB only.
d = d(:);
d = d(isfinite(d));
meanDiff = mean(d);
n = numel(d);
if n < 2
    lo = NaN;
    hi = NaN;
    return
end
stream = RandStream('mt19937ar', 'Seed', seed);
idx = randi(stream, n, n, nBoot);
boot = sort(mean(d(idx), 1));
lo = boot(max(1, floor(0.025 * nBoot)));
hi = boot(min(nBoot, ceil(0.975 * nBoot)));
end
