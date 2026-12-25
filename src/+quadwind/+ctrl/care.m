function [S, K] = care(A, B, Q, R)
%CARE  Continuous algebraic Riccati equation by the stable subspace of the Hamiltonian.
%   [S, K] = quadwind.ctrl.care(A, B, Q, R) solves A'S + SA - S B R^-1 B' S + Q = 0
%   (Astrom and Murray, Feedback Systems, eq. 7.33) and returns the LQR gain
%   K = R^-1 B' S (eq. 7.30). Method: an ordered real Schur form puts the n stable
%   eigenvalues of H = [A, -B R^-1 B'; -Q, -A'] first; with the first n Schur vectors
%   [U1; U2], S = U2 / U1 (docs/01_theory.md section 1.8). Base MATLAB only.
n = size(A, 1);
H = [A, -B * (R \ B'); -Q, -A'];
[U, T] = schur(H, 'real');
[U, T] = ordschur(U, T, 'lhp');
stable = real(ordeig(T));
if sum(stable < 0) ~= n
    error('quadwind:ctrl:care', 'the Hamiltonian has %d stable eigenvalues, not %d', ...
        sum(stable < 0), n);
end
S = U(n + 1:end, 1:n) / U(1:n, 1:n);
S = (S + S') / 2;
K = R \ (B' * S);
end
