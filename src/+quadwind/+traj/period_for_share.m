function [period, share] = period_for_share(cfg, V, target, Ts, tEnd)
%PERIOD_FOR_SHARE  Figure-eight period at which the path alone needs a given motor share.
%   [period, share] = quadwind.traj.period_for_share(cfg, V, target, Ts, tEnd) returns the
%   lap period (s) for which quadwind.traj.peak_share equals target (for example 0.95:
%   one motor at 95 % of its limit at the hardest point of the still-air path), keeping
%   the size, ramp and everything else in cfg. Bisection on the period between 0.5 s and
%   cfg.period_s, to 1 ms. A faster lap needs more thrust (accelerations grow as
%   1 / period^2), so the share falls as the period grows. This is the stress-case rule of
%   docs/DECISIONS.md D15.
lo = 0.5;
hi = cfg.period_s;
f = @(p) quadwind.traj.peak_share(setfield(cfg, 'period_s', p), V, Ts, tEnd); %#ok<SFLD>
if f(hi) > target
    error('quadwind:traj:share', 'the nominal path already needs more than %.2f', target);
end
if f(lo) < target
    error('quadwind:traj:share', 'even a %.1f s lap needs less than %.2f', lo, target);
end
while hi - lo > 1e-3
    mid = (lo + hi) / 2;
    if f(mid) > target
        lo = mid;
    else
        hi = mid;
    end
end
period = hi;
share = f(period);
end
