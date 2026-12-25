function R = reference(cfg, V, t)
%REFERENCE  Reference states and feedforward inputs along the figure of eight.
%   R = quadwind.traj.reference(cfg, V, t) for the trajectory config, the vehicle V and
%   times t (row vector, s). Every controller gets the same R (docs/DECISIONS.md D7).
%   Fields, one column per time:
%     t, p, v, a          time, position, velocity, acceleration (world)
%     tvec                thrust vector that flies the reference in still air (N, world)
%     eta                 reference attitude [roll; pitch; yaw = 0] (rad)
%     w                   reference body rates (rad/s)
%     uff                 feedforward [T; tau_x; tau_y; tau_z] (N, N m)
%     fff                 the same as four motor thrusts, V.Ainv * uff (N)
%   docs/01_theory.md section 1.6. The torque feedforward uses a central difference of
%   the analytic body rates.
t = t(:)';
R.t = t;
P = quadwind.traj.figure8(cfg, t);
R.p = P.p;
R.v = P.v;
R.a = P.a;
[R.tvec, R.eta, R.w, thrust] = attitude(P, V);
dt = 1e-4;
[~, ~, wPlus] = attitude(quadwind.traj.figure8(cfg, t + dt), V);
[~, ~, wMinus] = attitude(quadwind.traj.figure8(cfg, t - dt), V);
wDot = (wPlus - wMinus) / (2 * dt);
n = numel(t);
tau = zeros(3, n);
for k = 1:n
    tau(:, k) = V.J * wDot(:, k) + cross(R.w(:, k), V.J * R.w(:, k));
end
R.uff = [thrust; tau];
R.fff = V.Ainv * R.uff;
end

function [tvec, eta, w, thrust] = attitude(P, V)
%ATTITUDE  Thrust vector, attitude (yaw zero) and body rates that fly P in still air.
drag = V.kd * [P.v(1:2, :); zeros(1, size(P.v, 2))];
dragDot = V.kd * [P.a(1:2, :); zeros(1, size(P.a, 2))];
tvec = V.m * (P.a + [0; 0; V.g]) + drag;
tvecDot = V.m * P.j + dragDot;
n = size(tvec, 2);
thrust = vecnorm(tvec);
eta = zeros(3, n);
w = zeros(3, n);
for k = 1:n
    zb = tvec(:, k) / thrust(k);
    zbDot = (tvecDot(:, k) - (zb' * tvecDot(:, k)) * zb) / thrust(k);
    [~, roll, pitch] = quadwind.vehicle.tilt_rot(zb);
    rollDot = -zbDot(2) / sqrt(1 - zb(2)^2);
    pitchDot = (zb(3) * zbDot(1) - zb(1) * zbDot(3)) / (zb(1)^2 + zb(3)^2);
    eta(:, k) = [roll; pitch; 0];
    % body rates from Z-Y-X Euler rates with zero yaw rate
    w(:, k) = [rollDot; cos(roll) * pitchDot; -sin(roll) * pitchDot];
end
end
