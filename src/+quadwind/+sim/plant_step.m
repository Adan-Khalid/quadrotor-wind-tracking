function x = plant_step(x, t, h, omegaCmd, W, V)
%PLANT_STEP  One classical fourth-order Runge-Kutta step of the vehicle, then renormalise q.
%   x = quadwind.sim.plant_step(x, t, h, omegaCmd, W, V) advances the 17-element state
%   from t to t + h with the rotor speed command held and the wind field W
%   (quadwind.wind.make; [] for still air) read at each stage time.
k1 = quadwind.vehicle.deriv(x, omegaCmd, wind(W, t), V);
k2 = quadwind.vehicle.deriv(x + h / 2 * k1, omegaCmd, wind(W, t + h / 2), V);
k3 = quadwind.vehicle.deriv(x + h / 2 * k2, omegaCmd, wind(W, t + h / 2), V);
k4 = quadwind.vehicle.deriv(x + h * k3, omegaCmd, wind(W, t + h), V);
x = x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4);
x(7:10) = x(7:10) / norm(x(7:10));
end

function w = wind(W, t)
if isempty(W)
    w = zeros(3, 1);
else
    w = quadwind.wind.at(W, t);
end
end
