function V = params(cfg, payload)
%PARAMS  Vehicle parameters for the simulator and the controllers.
%   V = quadwind.vehicle.params(cfg, payload) builds the vehicle from the vehicle config
%   (config/vehicle.json) with a payload in kg added as a point mass at the centre
%   (inertia unchanged, docs/DECISIONS.md D3). Fields:
%     m, J, Jinv, g                 mass (kg), inertia (kg m^2), gravity (m/s^2)
%     rotorPos (4 x 3), spin (4 x 1) rotor positions (m, body) and turning (+1 ccw, -1 cw)
%     kf, km, cD, cR                motor constant, moment constant, drag coefficients
%     omegaMax, fMax                rotor speed limit (rad/s) and thrust limit per rotor (N)
%     tauUp, tauDown                motor time constants (s)
%     A, Ainv                       allocation [T; tau] = A f and its inverse
%     fHover, omegaHover, kd        hover thrust per rotor, hover rotor speed, linear drag
arguments
    cfg (1, 1) struct
    payload (1, 1) double {mustBeNonnegative} = 0
end
rotorPos = cfg.rotor_positions_m;
nRotor = size(rotorPos, 1);
mRotor = cfg.rotor_mass_kg;
J = diag(cfg.base_inertia_kg_m2);
for k = 1:nRotor
    r = rotorPos(k, :)';
    J = J + mRotor * ((r' * r) * eye(3) - (r * r'));
end
V.m = cfg.base_mass_kg + nRotor * mRotor + payload;
V.payload = payload;
V.J = J;
V.Jinv = inv(J);
V.g = cfg.gravity_m_per_s2;
V.rotorPos = rotorPos;
V.spin = ones(nRotor, 1);
V.spin(strcmp(cfg.rotor_turning, 'cw')) = -1;
V.kf = cfg.motor_constant_N_s2_per_rad2;
V.km = cfg.moment_constant_m;
V.cD = cfg.rotor_drag_coefficient_N_s2_per_m_rad;
V.cR = cfg.rolling_moment_coefficient;
V.omegaMax = cfg.max_rotor_speed_rad_per_s;
V.fMax = V.kf * V.omegaMax^2;
V.tauUp = cfg.time_constant_up_s;
V.tauDown = cfg.time_constant_down_s;
V.A = [ones(1, nRotor); rotorPos(:, 2)'; -rotorPos(:, 1)'; -(V.spin') * V.km];
V.Ainv = inv(V.A);
V.fHover = V.m * V.g / nRotor;
V.omegaHover = sqrt(V.fHover / V.kf);
V.kd = nRotor * V.omegaHover * V.cD;
end
