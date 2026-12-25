function Vd = scale_mass(V, factor)
%SCALE_MASS  The vehicle a controller believes in when its mass is off by a factor.
%   Vd = scale_mass(V, factor) multiplies the total mass by factor and updates what
%   depends on it (hover thrust and rotor speed, rotor-drag coefficient at hover). Inertia,
%   motors and geometry stay those of V. Used for the model-error experiment (E6).
Vd = V;
Vd.m = factor * V.m;
Vd.fHover = Vd.m * Vd.g / 4;
Vd.omegaHover = sqrt(Vd.fHover / Vd.kf);
Vd.kd = 4 * Vd.omegaHover * Vd.cD;
end
