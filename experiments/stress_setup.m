function F = stress_setup(C, payload, share)
%STRESS_SETUP  The stress case of docs/DECISIONS.md D15 ready to fly.
%   F = stress_setup(C, payload) uses the headline share of config/trajectory.json;
%   F = stress_setup(C, payload, share) another one. Returns the fields of flight_setup for
%   the faster lap, plus period (s), share (achieved) and C (the configs with that
%   period). The flight length and gust timing are those of the normal flight.
if nargin < 3
    share = C.trajectory.stress.headline_share;
end
Ts = 1 / C.control.control_rate_hz;
tEnd = C.trajectory.ramp_s + C.trajectory.laps * C.trajectory.period_s;
V = quadwind.vehicle.params(C.vehicle, payload);
[period, achieved] = quadwind.traj.period_for_share(C.trajectory, V, share, Ts, tEnd);
C.trajectory.period_s = period;
F = flight_setup(C, payload, tEnd);
F.period = period;
F.share = achieved;
F.C = C;
end
