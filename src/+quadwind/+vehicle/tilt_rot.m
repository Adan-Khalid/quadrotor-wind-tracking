function [R, roll, pitch] = tilt_rot(zb)
%TILT_ROT  Attitude with zero yaw whose body z axis points along zb.
%   [R, roll, pitch] = quadwind.vehicle.tilt_rot(zb) returns R = Ry(pitch) Rx(roll), so that
%   R e3 = zb / |zb| and the Z-Y-X yaw angle is exactly zero (docs/01_theory.md 1.6).
zb = zb / norm(zb);
roll = -asin(min(max(zb(2), -1), 1));
pitch = atan2(zb(1), zb(3));
cr = cos(roll);
sr = sin(roll);
cp = cos(pitch);
sp = sin(pitch);
R = [cp, sp * sr, sp * cr; 0, cr, -sr; -sp, cp * sr, cp * cr];
end
