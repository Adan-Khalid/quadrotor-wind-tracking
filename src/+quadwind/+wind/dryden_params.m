function D = dryden_params(cfg, level)
%DRYDEN_PARAMS  MIL-F-8785C low-altitude Dryden scale lengths and intensities.
%   D = quadwind.wind.dryden_params(cfg) uses the wind config (config/wind.json):
%   altitude, wind speed at 20 ft for the turbulence level, mean wind speed and the floor
%   on the frozen-turbulence speed. D = quadwind.wind.dryden_params(cfg, level) picks the
%   level ('light', 'moderate', 'severe') instead of cfg.turbulence_level.
%   Fields (SI units): L (3 x 1: L_u, L_v, L_w), sigma (3 x 1), V (frozen-turbulence speed).
%   Formulas: docs/01_theory.md section 1.5 (h in feet inside the formulas).
if nargin < 2
    level = cfg.turbulence_level;
end
ft = 0.3048;
kt = 0.514444;
hFt = cfg.altitude_m / ft;
lu = hFt / (0.177 + 0.000823 * hFt)^1.2 * ft;
lw = hFt * ft;
sigmaW = 0.1 * cfg.w20_kt.(level) * kt;
sigmaU = sigmaW / (0.177 + 0.000823 * hFt)^0.4;
D.L = [lu; lu; lw];
D.sigma = [sigmaU; sigmaU; sigmaW];
D.V = max(cfg.mean_wind_m_per_s, cfg.frozen_turbulence_speed_floor_m_per_s);
end
