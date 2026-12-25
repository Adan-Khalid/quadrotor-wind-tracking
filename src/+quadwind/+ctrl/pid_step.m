function [f, cs, info] = pid_step(cs, x, R, k, D, V)
%PID_STEP  One cascaded PID step: motor thrust commands f (4 x 1, before limiting).
%   [f, cs, info] = quadwind.ctrl.pid_step(cs, x, R, k, D, V) with controller state cs
%   (field z, the integral of p - p_ref), vehicle state x, reference R, step index k, gains D
%   (quadwind.ctrl.design_pid) and vehicle V. docs/01_theory.md section 1.10:
%   position PID -> thrust vector -> collective thrust and desired attitude (yaw zero) ->
%   attitude P -> rate P -> torques. The torque feedforward R.uff already holds
%   J w_ref' + w_ref x J w_ref, the same term the LQR and MPC get.
p = x(1:3);
v = x(4:6);
Rb = quadwind.vehicle.quat_to_rot(x(7:10));
w = x(11:13);
aCmd = D.kp * (R.p(:, k) - p) + D.kd * (R.v(:, k) - v) - D.ki * cs.z;
tvec = R.tvec(:, k) + V.m * aCmd;
thrust = tvec' * Rb(:, 3);
Rd = quadwind.vehicle.tilt_rot(tvec);
E = Rd' * Rb - Rb' * Rd;
eR = 0.5 * [E(3, 2); E(1, 3); E(2, 1)];
wCmd = -D.kAtt .* eR + Rb' * Rd * R.w(:, k);
tau = D.J * (D.kRate .* (wCmd - w)) + R.uff(2:4, k);
f = V.Ainv * [thrust; tau];
info.qp = false;
info.e = [p - R.p(:, k); v - R.v(:, k)];
end
