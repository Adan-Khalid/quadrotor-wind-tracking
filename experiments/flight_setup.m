function F = flight_setup(C, payload, tEnd)
%FLIGHT_SETUP  Vehicle, controllers, reference and scoring windows shared by every experiment.
%   F = flight_setup(C, payload) with the configs (quadwind.util.config) and the payload
%   (kg). F = flight_setup(C, payload, tEnd) sets the flight length (s) instead of
%   ramp + laps x period, so a faster lap keeps the same flight length and gust timing.
%   Fields: V (vehicle), ctrls (cell of the three designed controllers), R (reference at
%   the control rate with the MPC horizon appended), steps (control steps per flight),
%   tEnd (s), scoreFrom (s, end of the start ramp), gustWindow ([start, end] s).
F.V = quadwind.vehicle.params(C.vehicle, payload);
names = {'pid', 'lqr', 'mpc'};
F.ctrls = cell(1, 3);
for i = 1:3
    F.ctrls{i} = quadwind.ctrl.make(names{i}, F.V, C.control);
end
Ts = 1 / C.control.control_rate_hz;
if nargin < 3
    tEnd = C.trajectory.ramp_s + C.trajectory.laps * C.trajectory.period_s;
end
F.tEnd = tEnd;
F.steps = round(F.tEnd / Ts);
t = (0:F.steps + C.control.mpc.horizon_steps) * Ts;
F.R = quadwind.traj.reference(C.trajectory, F.V, t);
F.scoreFrom = C.trajectory.ramp_s;
G = C.wind.gust;
F.gustWindow = [G.start_s, G.start_s + G.rise_s + G.hold_s + G.fall_s + 3];
F.substeps = C.control.integrator_substeps;
end
