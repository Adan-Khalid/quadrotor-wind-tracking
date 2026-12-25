function e = error_state(x, R, k, z)
%ERROR_STATE  15-element error from the reference, as the LQR and MPC models use it.
%   e = quadwind.ctrl.error_state(x, R, k, z) for the vehicle state x (quadwind.vehicle.deriv),
%   the reference R (quadwind.traj.reference) at column k and the position-error integral z.
%   e = [p - p_ref; v - v_ref; eta - eta_ref (wrapped to +-pi); w - w_ref; z].
Rb = quadwind.vehicle.quat_to_rot(x(7:10));
eta = quadwind.vehicle.rot_to_euler(Rb);
dEta = eta - R.eta(:, k);
dEta = mod(dEta + pi, 2 * pi) - pi;
e = [x(1:3) - R.p(:, k); x(4:6) - R.v(:, k); dEta; x(11:13) - R.w(:, k); z];
end
