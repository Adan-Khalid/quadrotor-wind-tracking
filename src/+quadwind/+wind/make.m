function W = make(cfg, amplitude, seed, tEnd, h)
%MAKE  One wind field for one flight: mean wind, Dryden turbulence and one gust.
%   W = quadwind.wind.make(cfg, amplitude, seed, tEnd, h) uses the wind config
%   (config/wind.json), the gust amplitude in m/s, the turbulence seed (NaN for no
%   turbulence), the flight length tEnd (s) and the step h (s) at which the turbulence is
%   sampled and held. The same inputs always give the same wind. Read the wind at time t
%   with quadwind.wind.at(W, t).
%
%   The turbulence axes are u along the mean wind, v across it (horizontal) and w up.
%   Each filter starts from its stationary state, so the turbulence is statistically the
%   same over the whole flight.
toward = cfg.mean_wind_toward_deg_from_east;
W.mean = cfg.mean_wind_m_per_s * [cosd(toward); sind(toward); 0];
G = cfg.gust;
W.gust = struct('start_s', G.start_s, 'rise_s', G.rise_s, 'hold_s', G.hold_s, ...
    'fall_s', G.fall_s, 'amplitude', amplitude);
W.gustDir = [cosd(G.toward_deg_from_east); sind(G.toward_deg_from_east); 0];
W.h = h;
n = ceil(tEnd / h) + 2;
W.turb = zeros(3, n);
W.seed = seed;
if isnan(seed)
    return
end
D = quadwind.wind.dryden_params(cfg);
axesDir = [[cosd(toward); sind(toward); 0], [-sind(toward); cosd(toward); 0], [0; 0; 1]];
stream = RandStream('mt19937ar', 'Seed', seed);
names = {'u', 'v', 'w'};
for a = 1:3
    F = quadwind.wind.dryden_filter(D.sigma(a), D.L(a), D.V, names{a});
    [Ad, Qd, Pd] = quadwind.wind.discretise(F, h);
    m = size(Ad, 1);
    noise = chol(Qd + 1e-15 * eye(m), 'lower') * randn(stream, m, n);
    s = chol(Pd + 1e-15 * eye(m), 'lower') * randn(stream, m, 1);
    y = zeros(1, n);
    for k = 1:n
        y(k) = F.C * s;
        s = Ad * s + noise(:, k);
    end
    W.turb = W.turb + axesDir(:, a) * y;
end
end
