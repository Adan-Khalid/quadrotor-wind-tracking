function eta = rot_to_euler(R)
%ROT_TO_EULER  Z-Y-X Euler angles eta = [roll; pitch; yaw] of a rotation matrix (body to world).
eta = [atan2(R(3, 2), R(3, 3)); -asin(min(max(R(3, 1), -1), 1)); atan2(R(2, 1), R(1, 1))];
end
