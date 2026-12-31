function log = fly(c, V, R, W, opts)
%FLY  Fly one controller along the reference through one wind field.
%   log = quadwind.sim.fly(c, V, R, W) with a controller from quadwind.ctrl.make, the
%   vehicle V, a reference R from quadwind.traj.reference (sampled at the control rate,
%   with at least c.horizon extra columns) and a wind field W (quadwind.wind.make, or []
%   for still air). The controller runs at the reference's sample time with a zero-order
%   hold; the plant is integrated with RK4 at opts.substeps steps per control step.
%   Motor commands are limited to [0, V.fMax] by clipping, or with opts.desaturate by
%   quadwind.ctrl.desaturate (roll and pitch first). The position integral is frozen while a
%   motor is at a limit (docs/DECISIONS.md D7).
%   log fields, one column per control step: t, p, pRef, v, eta, w, omega, fCmd (before
%   limiting), fOut (after), sat (any motor command at a limit), clip (a command outside
%   [0, f_max] had to be cut), qp (MPC used quadprog), qpFail (quadprog ran and returned
%   no solution, so the clipped unconstrained plan was used), compute (s, controller call
%   only), limiting (s, the clipping or desaturation after it); plus fMax (N), diverged
%   (true if the error passed opts.divergeAt metres or the state stopped being finite)
%   and steps.
arguments
    c (1, 1) struct
    V (1, 1) struct
    R (1, 1) struct
    W
    opts.substeps (1, 1) double = 10
    opts.steps (1, 1) double = NaN
    opts.divergeAt (1, 1) double = 20
    opts.desaturate (1, 1) logical = false
end
Ts = R.t(2) - R.t(1);
n = opts.steps;
if isnan(n)
    n = numel(R.t) - c.horizon;
end
h = Ts / opts.substeps;
tol = 1e-3 * V.fMax;

x = [R.p(:, 1); R.v(:, 1); quadwind.vehicle.euler_to_quat(R.eta(:, 1)); R.w(:, 1); ...
    sqrt(max(R.fff(:, 1), 0) / V.kf)];
cs = c.init;

log.t = R.t(1:n);
log.p = nan(3, n);
log.pRef = R.p(:, 1:n);
log.v = nan(3, n);
log.eta = nan(3, n);
log.w = nan(3, n);
log.omega = nan(4, n);
log.fCmd = nan(4, n);
log.fOut = nan(4, n);
log.sat = false(1, n);
log.clip = false(1, n);
log.qp = false(1, n);
log.qpFail = false(1, n);
log.compute = nan(1, n);
log.limiting = nan(1, n);
log.diverged = false;
log.fMax = V.fMax;
log.steps = n;

for k = 1:n
    t = R.t(k);
    started = tic;
    [fCmd, cs, info] = c.step(cs, x, R, k);
    log.compute(k) = toc(started);
    started = tic;
    if opts.desaturate
        fOut = quadwind.ctrl.desaturate(fCmd, V);
    else
        fOut = min(max(fCmd, 0), V.fMax);
    end
    log.limiting(k) = toc(started);
    sat = any(fCmd <= tol | fCmd >= V.fMax - tol);
    if ~sat
        cs.z = cs.z + Ts * (x(1:3) - R.p(:, k));
    end
    log.p(:, k) = x(1:3);
    log.v(:, k) = x(4:6);
    log.eta(:, k) = quadwind.vehicle.rot_to_euler(quadwind.vehicle.quat_to_rot(x(7:10)));
    log.w(:, k) = x(11:13);
    log.omega(:, k) = x(14:17);
    log.fCmd(:, k) = fCmd;
    log.fOut(:, k) = fOut;
    log.sat(k) = sat;
    log.clip(k) = any(abs(fCmd - fOut) > tol);
    log.qp(k) = info.qp;
    log.qpFail(k) = info.qp && isfield(info, 'exitflag') && ~(info.exitflag > 0);
    omegaCmd = sqrt(fOut / V.kf);
    for i = 1:opts.substeps
        x = quadwind.sim.plant_step(x, t + (i - 1) * h, h, omegaCmd, W, V);
    end
    if ~all(isfinite(x)) || norm(x(1:3) - R.p(:, min(k + 1, numel(R.t)))) > opts.divergeAt
        log.diverged = true;
        log.steps = k;
        break
    end
end
end
