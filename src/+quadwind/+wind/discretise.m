function [Ad, Qd, Pd] = discretise(F, h)
%DISCRETISE  Exact discrete form of a shaping filter driven by white noise (Van Loan).
%   [Ad, Qd, Pd] = quadwind.wind.discretise(F, h) for x' = F.A x + F.B w with white noise
%   of intensity F.q and step h: x(k+1) = Ad x(k) + n(k), n ~ N(0, Qd). Pd is the
%   stationary covariance, the solution of Pd = Ad Pd Ad' + Qd.
n = size(F.A, 1);
M = [-F.A, F.B * F.q * F.B'; zeros(n), F.A'] * h;
E = expm(M);
Ad = E(n + 1:end, n + 1:end)';
Qd = Ad * E(1:n, n + 1:end);
Qd = (Qd + Qd') / 2;
Pd = reshape((eye(n^2) - kron(Ad, Ad)) \ Qd(:), n, n);
Pd = (Pd + Pd') / 2;
end
