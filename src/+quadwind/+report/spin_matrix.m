function T = spin_matrix(hub, angle)
%SPIN_MATRIX  4 x 4 transform that turns a part by angle (rad) about the vertical axis
%   through the point hub (3 x 1), as a rotor turns about its shaft:
%   T = quadwind.report.spin_matrix(hub, angle).
hub = hub(:);
c = cos(angle);
s = sin(angle);
R = [c, -s, 0; s, c, 0; 0, 0, 1];
T = [R, hub - R * hub; 0, 0, 0, 1];
end
