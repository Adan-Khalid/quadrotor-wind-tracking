function g = gust(t, G)
%GUST  Gust speed (m/s) at times t: 1-cosine rise, hold, mirrored 1-cosine fall.
%   g = quadwind.wind.gust(t, G) with G.start_s, G.rise_s, G.hold_s, G.fall_s and the
%   amplitude G.amplitude (m/s). docs/01_theory.md section 1.5. Works on arrays of t.
t0 = G.start_s;
t1 = t0 + G.rise_s + G.hold_s;
t2 = t1 + G.fall_s;
g = zeros(size(t));
rise = t >= t0 & t < t0 + G.rise_s;
hold = t >= t0 + G.rise_s & t < t1;
fall = t >= t1 & t < t2;
g(rise) = G.amplitude / 2 * (1 - cos(pi * (t(rise) - t0) / G.rise_s));
g(hold) = G.amplitude;
g(fall) = G.amplitude / 2 * (1 + cos(pi * (t(fall) - t1) / G.fall_s));
end
