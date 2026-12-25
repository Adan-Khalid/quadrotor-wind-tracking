function [S, K, iterations] = dare(A, B, Q, R)
%DARE  Discrete algebraic Riccati equation by the structured doubling algorithm.
%   [S, K] = quadwind.ctrl.dare(A, B, Q, R) solves
%   S = A'SA - A'SB (R + B'SB)^-1 B'SA + Q and returns the discrete LQR gain
%   K = (R + B'SB)^-1 B'SA, so that u(k) = -K x(k).
%   Doubling (docs/01_theory.md section 1.8): with G = B R^-1 B',
%     A <- A (I + G H)^-1 A,  G <- G + A (I + G H)^-1 G A',  H <- H + A' H (I + G H)^-1 A,
%   starting from H = Q; H converges quadratically to S. Base MATLAB only.
n = size(A, 1);
G = B * (R \ B');
H = Q;
Ak = A;
I = eye(n);
iterations = 0;
for iterations = 1:100
    W = I + G * H;
    WA = W \ Ak;
    WG = W \ G;
    Hnew = H + Ak' * H * WA;
    G = G + Ak * WG * Ak';
    Ak = Ak * WA;
    Hnew = (Hnew + Hnew') / 2;
    G = (G + G') / 2;
    change = norm(Hnew - H, 1) / max(1, norm(Hnew, 1));
    H = Hnew;
    if change < 1e-14
        break
    end
end
if change >= 1e-14
    warning('quadwind:ctrl:dare', 'doubling stopped after %d steps, relative change %.1e', ...
        iterations, change);
end
S = H;
K = (R + B' * S * B) \ (B' * S * A);
end
