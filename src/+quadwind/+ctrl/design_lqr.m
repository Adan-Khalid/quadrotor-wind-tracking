function D = design_lqr(V, cfg)
%DESIGN_LQR  Discrete LQR on the hover model with Bryson weights (docs/DECISIONS.md D9).
%   D = quadwind.ctrl.design_lqr(V, cfg) with the vehicle V and the control config
%   (config/control.json). Fields:
%     Ts, A, B, Ad, Bd, Bdf   sample time, continuous and discrete models (u and motor input)
%     Q, R, Rf                Bryson weights; Rf = V.A' * R * V.A for the motor thrusts
%     S, K, Kf                Riccati solution, gain on u = [dT; tau], gain on the thrusts
%   u = uff - K e and f = fff - Kf e give the same command (docs/01_theory.md 1.8).
L = quadwind.vehicle.hover_model(V);
bx = cfg.lqr.bryson_max_state;
bu = cfg.lqr.bryson_max_input;
D.Ts = 1 / cfg.control_rate_hz;
D.A = L.A;
D.B = L.B;
D.Q = diag(1 ./ [bx.position_m * [1, 1, 1], bx.velocity_m_per_s * [1, 1, 1], ...
    bx.angle_rad * [1, 1, 1], bx.rate_rad_per_s * [1, 1, 1], ...
    bx.position_integral_m_s * [1, 1, 1]].^2);
D.R = diag(1 ./ [bu.collective_thrust_N, bu.roll_pitch_torque_N_m, ...
    bu.roll_pitch_torque_N_m, bu.yaw_torque_N_m].^2);
D.Rf = V.A' * D.R * V.A;
[D.Ad, D.Bd] = quadwind.ctrl.c2d_zoh(L.A, L.B, D.Ts);
D.Bdf = D.Bd * V.A;
[D.S, D.K] = quadwind.ctrl.dare(D.Ad, D.Bd, D.Q, D.R);
D.Kf = V.Ainv * D.K;
end
