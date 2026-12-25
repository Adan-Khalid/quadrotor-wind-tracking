function dx = deriv(x, omegaCmd, wAir, V)
%DERIV  Time derivative of the full nonlinear vehicle state (docs/01_theory.md 1.2 to 1.4).
%   dx = quadwind.vehicle.deriv(x, omegaCmd, wAir, V) with the 17-element state
%     x = [p (3, world, m); v (3, world, m/s); q (4, unit quaternion, body to world);
%          w (3, body rates, rad/s); Omega (4, rotor speeds, rad/s)],
%   the commanded rotor speeds omegaCmd (4 x 1, rad/s), the wind wAir (3 x 1, world, m/s)
%   and the vehicle V from quadwind.vehicle.params.
v = x(4:6);
q = x(7:10);
w = x(11:13);
om = x(14:17);
R = quadwind.vehicle.quat_to_rot(q);

f = V.kf * om.^2;
vr = R' * (v - wAir);
vPerp = [vr(1); vr(2); 0];
omSum = sum(om);
force = [0; 0; sum(f)] - V.cD * omSum * vPerp;

tauThrust = [V.rotorPos(:, 2)' * f; -V.rotorPos(:, 1)' * f; -V.km * (V.spin' * f)];
rOm = V.rotorPos' * om;
tauDrag = -V.cD * cross(rOm, vPerp);
tauRoll = -V.cR * omSum * vPerp;
tau = tauThrust + tauDrag + tauRoll;

dv = R * force / V.m - [0; 0; V.g];
dq = 0.5 * quadwind.vehicle.quat_mult(q, [0; w]);
dw = V.Jinv * (tau - cross(w, V.J * w));

cmd = min(max(omegaCmd, 0), V.omegaMax);
tauMotor = V.tauDown * ones(size(om));
tauMotor(cmd > om) = V.tauUp;
dOm = (cmd - om) ./ tauMotor;

dx = [v; dv; dq; dw; dOm];
end
