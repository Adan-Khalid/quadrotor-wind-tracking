function [f, cs, info] = mpc_step(cs, x, R, k, M, V)
%MPC_STEP  One MPC step with motor-thrust bounds (docs/01_theory.md section 1.9).
%   [f, cs, info] = quadwind.ctrl.mpc_step(cs, x, R, k, M, V) with controller state cs
%   (fields z, the position-error integral, and U, the previous input plan), vehicle
%   state x, reference R (with at least k + M.N - 1 columns), step k, MPC design M
%   (quadwind.ctrl.design_mpc) and vehicle V.
%   The unconstrained plan Kunc e is used when it respects every bound; otherwise
%   quadprog solves the bounded problem, warm-started from the shifted previous plan.
%   info.qp says whether quadprog ran, info.exitflag what it returned.
e = quadwind.ctrl.error_state(x, R, k, cs.z);
cols = min(k:k + M.N - 1, size(R.fff, 2));
fff = R.fff(:, cols);
lb = -fff(:);
ub = V.fMax - fff(:);
U = M.Kunc * e;
info.qp = false;
info.exitflag = NaN;
if any(U < lb) || any(U > ub)
    info.qp = true;
    nu = size(fff, 1);
    if isempty(cs.U)
        U0 = U;
    else
        U0 = [cs.U(nu + 1:end); cs.U(end - nu + 1:end)];
    end
    U0 = min(max(U0, lb), ub);
    if isempty(M.opts)
        error('quadwind:ctrl:noQuadprog', 'the MPC needs quadprog (Optimization Toolbox)');
    end
    [Uqp, ~, exitflag] = quadprog(M.H, M.F * e, [], [], [], [], lb, ub, U0, M.opts);
    info.exitflag = exitflag;
    if exitflag > 0
        U = Uqp;
    else
        U = min(max(U, lb), ub);
    end
end
cs.U = U;
f = fff(:, 1) + U(1:size(fff, 1));
info.e = e;
end
