function [Ad, Bd] = c2d_zoh(A, B, Ts)
%C2D_ZOH  Zero-order-hold discretisation: [Ad Bd; 0 I] = expm([A B; 0 0] Ts).
n = size(A, 1);
m = size(B, 2);
E = expm([A, B; zeros(m, n + m)] * Ts);
Ad = E(1:n, 1:n);
Bd = E(1:n, n + 1:end);
end
