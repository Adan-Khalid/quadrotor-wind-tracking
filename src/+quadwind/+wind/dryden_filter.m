function F = dryden_filter(sigma, L, V, axisName)
%DRYDEN_FILTER  State-space form of one Dryden shaping filter (MIL-F-8785C).
%   F = quadwind.wind.dryden_filter(sigma, L, V, axisName) for axisName 'u' (first order)
%   or 'v' / 'w' (second order with a zero). Returns F.A, F.B, F.C and the white-noise
%   intensity F.q = pi, so that the output variance is sigma^2 (docs/01_theory.md 1.5).
tau = L / V;
switch axisName
    case 'u'
        k = sigma * sqrt(2 * L / (pi * V));
        F.A = -1 / tau;
        F.B = 1;
        F.C = k / tau;
    case {'v', 'w'}
        k = sigma * sqrt(L / (pi * V));
        F.A = [0, 1; -1 / tau^2, -2 / tau];
        F.B = [0; 1];
        F.C = [k / tau^2, k * sqrt(3) / tau];
    otherwise
        error('quadwind:wind:axis', 'axis must be u, v or w, not %s', axisName);
end
F.q = pi;
end
