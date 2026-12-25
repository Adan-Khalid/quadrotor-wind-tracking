function P = figure8(cfg, t)
%FIGURE8  The figure of eight and its first four derivatives at times t (row vector, s).
%   P = quadwind.traj.figure8(cfg, t) with the trajectory config (config/trajectory.json)
%   returns 3 x numel(t) arrays P.p, P.v, P.a, P.j, P.s (position to snap, world frame).
%   The path is (A_x sin s, A_y sin 2s, z0); the path parameter s starts at rest and
%   reaches its full rate after cfg.ramp_s through a smooth step whose first three
%   derivatives vanish at both ends (docs/01_theory.md section 1.6).
t = t(:)';
w = 2 * pi / cfg.period_s;
tr = cfg.ramp_s;
tau = min(t / tr, 1);
ramping = t < tr;

sig = 35 * tau.^4 - 84 * tau.^5 + 70 * tau.^6 - 20 * tau.^7;
sig1 = 140 * tau.^3 - 420 * tau.^4 + 420 * tau.^5 - 140 * tau.^6;
sig2 = 420 * tau.^2 - 1680 * tau.^3 + 2100 * tau.^4 - 840 * tau.^5;
sig3 = 840 * tau - 5040 * tau.^2 + 8400 * tau.^3 - 4200 * tau.^4;
sigInt = 7 * tau.^5 - 14 * tau.^6 + 10 * tau.^7 - 2.5 * tau.^8;

s = w * tr * 0.5 + w * (t - tr);
s(ramping) = w * tr * sigInt(ramping);
s1 = w * ones(size(t));
s1(ramping) = w * sig(ramping);
s2 = zeros(size(t));
s3 = zeros(size(t));
s4 = zeros(size(t));
s2(ramping) = w * sig1(ramping) / tr;
s3(ramping) = w * sig2(ramping) / tr^2;
s4(ramping) = w * sig3(ramping) / tr^3;

ax = cfg.half_length_x_m;
ay = cfg.half_width_y_m;
% derivatives of the path f(s) with respect to s
f0 = [ax * sin(s); ay * sin(2 * s)];
f1 = [ax * cos(s); 2 * ay * cos(2 * s)];
f2 = [-ax * sin(s); -4 * ay * sin(2 * s)];
f3 = [-ax * cos(s); -8 * ay * cos(2 * s)];
f4 = [ax * sin(s); 16 * ay * sin(2 * s)];

z = zeros(size(t));
P.p = [f0; cfg.altitude_m + z];
P.v = [f1 .* s1; z];
P.a = [f2 .* s1.^2 + f1 .* s2; z];
P.j = [f3 .* s1.^3 + 3 * f2 .* s1 .* s2 + f1 .* s3; z];
P.s = [f4 .* s1.^4 + 6 * f3 .* s1.^2 .* s2 + 3 * f2 .* s2.^2 + 4 * f2 .* s1 .* s3 + f1 .* s4; z];
end
