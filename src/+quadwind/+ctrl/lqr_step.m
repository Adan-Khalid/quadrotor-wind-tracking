function [f, cs, info] = lqr_step(cs, x, R, k, D)
%LQR_STEP  One LQR control step: motor thrust commands f (4 x 1, before limiting).
%   [f, cs, info] = quadwind.ctrl.lqr_step(cs, x, R, k, D) with controller state cs (field
%   z, the position-error integral), vehicle state x, reference R, step index k and design D
%   (quadwind.ctrl.design_lqr). f = fff - Kf e (docs/01_theory.md 1.8).
e = quadwind.ctrl.error_state(x, R, k, cs.z);
f = R.fff(:, k) - D.Kf * e;
info.qp = false;
info.e = e;
end
