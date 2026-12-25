function w = at(W, t)
%AT  Wind velocity (3 x 1, world, m/s) at time t (s) from a wind field made by quadwind.wind.make.
%   The gust is evaluated exactly at t; the turbulence is held over each step W.h.
k = min(floor(t / W.h) + 1, size(W.turb, 2));
w = W.mean + quadwind.wind.gust(t, W.gust) * W.gustDir + W.turb(:, k);
end
