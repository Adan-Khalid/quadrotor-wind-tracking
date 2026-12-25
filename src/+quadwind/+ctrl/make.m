function c = make(name, V, cfg)
%MAKE  A designed controller ready to fly: 'pid', 'lqr' or 'mpc'.
%   c = quadwind.ctrl.make(name, V, cfg) designs the controller for the vehicle V with
%   the control config (config/control.json) and returns
%     c.name, c.label        short name and plain label
%     c.design               the design struct
%     c.step                 function handle [f, cs, info] = c.step(cs, x, R, k)
%     c.init                 initial controller state (z = 0, empty MPC plan)
%     c.horizon              reference columns needed ahead of the current step
%   All three share the reference, feedforward, rate, allocation and limits
%   (docs/DECISIONS.md D7).
c.name = name;
c.init = struct('z', zeros(3, 1), 'U', []);
c.horizon = 1;
switch name
    case 'pid'
        D = quadwind.ctrl.design_pid(V, cfg);
        c.label = 'Cascaded PID';
        c.step = @(cs, x, R, k) quadwind.ctrl.pid_step(cs, x, R, k, D, V);
    case 'lqr'
        D = quadwind.ctrl.design_lqr(V, cfg);
        c.label = 'LQR';
        c.step = @(cs, x, R, k) quadwind.ctrl.lqr_step(cs, x, R, k, D);
    case 'mpc'
        L = quadwind.ctrl.design_lqr(V, cfg);
        D = quadwind.ctrl.design_mpc(L, cfg.mpc.horizon_steps);
        D.lqr = L;
        c.label = 'MPC with motor limits';
        c.horizon = cfg.mpc.horizon_steps;
        c.step = @(cs, x, R, k) quadwind.ctrl.mpc_step(cs, x, R, k, D, V);
    otherwise
        error('quadwind:ctrl:name', 'unknown controller %s', name);
end
c.design = D;
end
