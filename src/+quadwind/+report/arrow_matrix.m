function T = arrow_matrix(sc, len)
%ARROW_MATRIX  Place the gust arrow of a quadwind.report.flight_scene with length len (m).
%   T = quadwind.report.arrow_matrix(sc, len) starts the unit arrow at sc.arrowStart, turns
%   it to sc.arrowYaw and scales it to len. A length near zero gives a scale of a
%   thousandth, so the matrix stays invertible; hide the arrow then.
s = max(len, 1e-3);
c = cos(sc.arrowYaw);
n = sin(sc.arrowYaw);
T = [s * [c, -n, 0; n, c, 0; 0, 0, 1], sc.arrowStart(:); 0, 0, 0, 1];
end
