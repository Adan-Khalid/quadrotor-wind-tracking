function D = design_pid(V, cfg)
%DESIGN_PID  Cascaded PID gains by pole placement on the hover model (docs/01_theory.md 1.10).
%   D = quadwind.ctrl.design_pid(V, cfg) with the vehicle V and the control config.
%   Position loop (per axis): poles at the roots of
%   (s^2 + 2 zeta_p omega_p s + omega_p^2)(s + omega_i), omega_i = fraction * omega_p.
%   Attitude: rate command k_att e_R, torque J k_rate (w_cmd - w), so each axis has natural
%   frequency omega and damping zeta with k_rate = 2 zeta omega, k_att = omega / (2 zeta).
c = cfg.pid;
D.Ts = 1 / cfg.control_rate_hz;
wp = c.position_natural_frequency_rad_per_s;
zp = c.position_damping;
wi = c.position_integral_fraction * wp;
D.kp = wp^2 + 2 * zp * wp * wi;
D.kd = 2 * zp * wp + wi;
D.ki = wp^2 * wi;
wa = c.attitude_natural_frequency_rad_per_s;
za = c.attitude_damping;
wy = c.yaw_natural_frequency_rad_per_s;
zy = c.yaw_damping;
D.kAtt = [wa / (2 * za); wa / (2 * za); wy / (2 * zy)];
D.kRate = [2 * za * wa; 2 * za * wa; 2 * zy * wy];
D.J = V.J;
end
