function q = euler_to_quat(eta)
%EULER_TO_QUAT  Unit quaternion (scalar first) from Z-Y-X Euler angles eta = [roll; pitch; yaw].
%   The rotation is R = Rz(yaw) Ry(pitch) Rx(roll), body to world.
c = cos(eta(:) / 2);
s = sin(eta(:) / 2);
q = [c(1) * c(2) * c(3) + s(1) * s(2) * s(3); ...
    s(1) * c(2) * c(3) - c(1) * s(2) * s(3); ...
    c(1) * s(2) * c(3) + s(1) * c(2) * s(3); ...
    c(1) * c(2) * s(3) - s(1) * s(2) * c(3)];
end
