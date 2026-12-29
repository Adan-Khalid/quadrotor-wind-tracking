function T = sdf_pose(text)
%SDF_POSE  4 x 4 transform of an SDFormat pose 'x y z roll pitch yaw' (m, rad).
%   T = quadwind.report.sdf_pose(text). The rotation is R = Rz(yaw) Ry(pitch) Rx(roll),
%   fixed-axis roll, then pitch, then yaw, as SDFormat defines it. An empty text is the
%   identity.
v = sscanf(char(text), '%f');
T = eye(4);
if isempty(v)
    return
end
if numel(v) ~= 6
    error('quadwind:report:sdfPose', 'an SDF pose has 6 numbers, got "%s"', char(text));
end
r = v(4);
p = v(5);
y = v(6);
Rx = [1, 0, 0; 0, cos(r), -sin(r); 0, sin(r), cos(r)];
Ry = [cos(p), 0, sin(p); 0, 1, 0; -sin(p), 0, cos(p)];
Rz = [cos(y), -sin(y), 0; sin(y), cos(y), 0; 0, 0, 1];
T(1:3, 1:3) = Rz * Ry * Rx;
T(1:3, 4) = v(1:3);
end
