function s = peak_share(cfg, V, Ts, tEnd)
%PEAK_SHARE  Largest feedforward motor thrust over a still-air flight, as a share of f_max.
%   s = quadwind.traj.peak_share(cfg, V, Ts, tEnd) samples the reference of the trajectory
%   config cfg every Ts seconds from 0 to tEnd for the vehicle V and returns
%   max_k max_i f_ff,i(t_k) / V.fMax. A share of 1 means the path alone needs one motor at
%   its limit, with nothing left for the feedback.
R = quadwind.traj.reference(cfg, V, 0:Ts:tEnd);
s = max(R.fff(:)) / V.fMax;
end
