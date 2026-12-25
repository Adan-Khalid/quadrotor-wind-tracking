function L = hover_model(V)
%HOVER_MODEL  Linear model about hover, derived by hand (docs/01_theory.md 1.7).
%   L = quadwind.vehicle.hover_model(V) returns
%     L.A (15 x 15), L.B (15 x 4)  continuous model with state
%                                  [p (3); v (3); eta = roll, pitch, yaw (3); w (3); z (3)]
%                                  and input u = [dT; tau_x; tau_y; tau_z]
%     L.Bf = L.B * V.A             the same model with the four motor thrusts as input
%   z is the integral of the position error, added for integral action.
g = V.g;
P = diag([1, 1, 0]);
rsum = sum(V.rotorPos, 1)';
Mv = -V.omegaHover * V.cD * skew(rsum) * P - numel(V.spin) * V.omegaHover * V.cR * P;

Z = zeros(3);
I = eye(3);
G = g * [0, 1, 0; -1, 0, 0; 0, 0, 0];
L.A = [Z, I, Z, Z, Z; ...
    Z, -(V.kd / V.m) * P, G, Z, Z; ...
    Z, Z, Z, I, Z; ...
    Z, V.Jinv * Mv, Z, Z, Z; ...
    I, Z, Z, Z, Z];
L.B = [zeros(3, 4); ...
    [0, 0, 0, 0; 0, 0, 0, 0; 1 / V.m, 0, 0, 0]; ...
    zeros(3, 4); ...
    [zeros(3, 1), V.Jinv]; ...
    zeros(3, 4)];
L.Bf = L.B * V.A;
end

function S = skew(a)
%SKEW  Cross-product matrix, skew(a) * b = cross(a, b).
S = [0, -a(3), a(2); a(3), 0, -a(1); -a(2), a(1), 0];
end
