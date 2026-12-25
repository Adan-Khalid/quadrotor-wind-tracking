function M = design_mpc(D, N)
%DESIGN_MPC  Condensed MPC with motor-thrust bounds on the LQR's model (docs/01_theory.md 1.9).
%   M = quadwind.ctrl.design_mpc(D, N) with the LQR design D (quadwind.ctrl.design_lqr) and
%   the horizon N. The inputs are the motor-thrust deviations from the feedforward. With
%   the Riccati solution as terminal weight, the first move equals the LQR's whenever no
%   bound is active. Fields:
%     N, H, F            1/2 U'HU + (F e)'U is the cost for the stacked inputs U (4N x 1)
%     Kunc               -H \ F, the unconstrained solution U = Kunc e
%     S                  terminal weight (Riccati solution for the motor-thrust input)
%     opts               quadprog options (active set, warm start), [] without quadprog
nx = size(D.Ad, 1);
nu = size(D.Bdf, 2);
[S, ~] = quadwind.ctrl.dare(D.Ad, D.Bdf, D.Q, D.Rf);
Phi = zeros(nx * N, nx);
Gam = zeros(nx * N, nu * N);
Ak = eye(nx);
for i = 1:N
    rows = (i - 1) * nx + (1:nx);
    for j = 1:i
        cols = (j - 1) * nu + (1:nu);
        Gam(rows, cols) = mpower(D.Ad, i - j) * D.Bdf;
    end
    Ak = D.Ad * Ak;
    Phi(rows, :) = Ak;
end
Qbar = kron(eye(N), D.Q);
Qbar(end - nx + 1:end, end - nx + 1:end) = S;
Rbar = kron(eye(N), D.Rf);
M.N = N;
M.S = S;
M.H = 2 * (Gam' * Qbar * Gam + Rbar);
M.H = (M.H + M.H') / 2;
M.F = 2 * Gam' * Qbar * Phi;
M.Kunc = -(M.H \ M.F);
M.opts = [];
if exist('quadprog', 'file') == 2
    M.opts = optimoptions('quadprog', 'Algorithm', 'active-set', 'Display', 'off');
end
end
