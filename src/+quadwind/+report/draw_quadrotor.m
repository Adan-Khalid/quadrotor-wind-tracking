function h = draw_quadrotor(ax, V, accent, opts)
%DRAW_QUADROTOR  Shaded 3D model of the quadrotor, grouped under one hgtransform.
%   h = quadwind.report.draw_quadrotor(ax, V, accent) draws in axes ax a model of the
%   vehicle V (quadwind.vehicle.params) in its body frame (x forward, y left, z up): round
%   arms from the centre to the rotor positions V.rotorPos, a motor and a translucent disc
%   for each spinning propeller with two blurred blades, two centre plates with a top cover
%   in the colour accent, a battery and two landing skids. Every part is a child of the
%   returned hgtransform h, so one matrix places the whole model:
%   h.Matrix = quadwind.report.pose_matrix(p, R, scale). Only the rotor positions come
%   from the vehicle; the other sizes are drawing proportions of a frame of this class.
%   Options (name-value): 'propAlpha' opacity of the propeller discs (0.3), 'detail'
%   facets around each round part (20), 'shadow' (false) draws every part in one dark,
%   translucent, unlit colour, for a shadow placed with a flattening matrix.
arguments
    ax
    V struct
    accent (1, 3) double
    opts.propAlpha (1, 1) double = 0.3
    opts.detail (1, 1) double = 20
    opts.shadow (1, 1) logical = false
end
h = hgtransform('Parent', ax);
look = struct('carbon', [0.16, 0.16, 0.17], 'metal', [0.58, 0.59, 0.62], ...
    'battery', [0.27, 0.28, 0.30], 'accent', accent, 'shadow', opts.shadow, ...
    'propAlpha', opts.propAlpha);
n = opts.detail;
rotors = V.rotorPos';
armZ = 0.03;
propR = 0.12;
for j = 1:size(rotors, 2)
    centre = [rotors(1:2, j); armZ];
    rotorZ = rotors(3, j);
    tube(h, [0; 0; armZ], centre, 0.009, look.carbon, n, look);
    tube(h, centre - [0; 0; 0.012], [rotors(1:2, j); rotorZ - 0.006], 0.019, ...
        look.metal, n, look);
    tube(h, [rotors(1:2, j); rotorZ - 0.006], [rotors(1:2, j); rotorZ + 0.004], 0.006, ...
        look.carbon, n, look);
    disc(h, [rotors(1:2, j); rotorZ], propR, look, 3 * n);
    blades(h, [rotors(1:2, j); rotorZ + 0.002], propR, 0.6 + 1.1 * j, look);
end
plateXY = rounded_square(0.075, 0.03, n);
slab(h, plateXY, 0.014, 0.019, look.carbon, look);
slab(h, plateXY, 0.040, 0.045, look.carbon, look);
dome(h, [0; 0; 0.045], [0.062, 0.048, 0.03], look.accent, n, look);
slab(h, rounded_square([0.065, 0.026], 0.006, n), -0.025, 0.012, look.battery, look);
for side = [-1, 1]
    for front = [-1, 1]
        tube(h, [0.045 * front; 0.06 * side; 0.014], [0.06 * front; 0.095 * side; -0.15], ...
            0.006, look.carbon, n, look);
    end
    tube(h, [-0.13; 0.095 * side; -0.15], [0.13; 0.095 * side; -0.15], 0.007, ...
        look.carbon, n, look);
end
end

function tube(parent, a, b, r, colour, n, look)
%TUBE  Closed cylinder of radius r from point a to point b.
[x, y, z] = cylinder(r, n);
d = b - a;
len = norm(d);
R = from_z(d / len);
P = R * [x(:)'; y(:)'; len * z(:)'] + a;
X = reshape(P(1, :), size(x));
Y = reshape(P(2, :), size(x));
Z = reshape(P(3, :), size(x));
shaded_surface(parent, X, Y, Z, colour, look);
shaded_patch(parent, X(1, :), Y(1, :), Z(1, :), colour, look);
shaded_patch(parent, X(2, :), Y(2, :), Z(2, :), colour, look);
end

function slab(parent, xy, z0, z1, colour, look)
%SLAB  A flat plate: the outline xy (2 x m) extruded from height z0 to z1.
m = size(xy, 2);
shaded_patch(parent, xy(1, :), xy(2, :), z1 * ones(1, m), colour, look);
shaded_patch(parent, xy(1, :), xy(2, :), z0 * ones(1, m), colour, look);
X = [xy(1, [1:end, 1]); xy(1, [1:end, 1])];
Y = [xy(2, [1:end, 1]); xy(2, [1:end, 1])];
Z = [z0 * ones(1, m + 1); z1 * ones(1, m + 1)];
shaded_surface(parent, X, Y, Z, colour, look);
end

function dome(parent, c, radii, colour, n, look)
%DOME  Upper half of an ellipsoid centred at c.
[x, y, z] = sphere(2 * n);
keep = z(:, 1) >= -1e-9;
X = c(1) + radii(1) * x(keep, :);
Y = c(2) + radii(2) * y(keep, :);
Z = c(3) + radii(3) * z(keep, :);
shaded_surface(parent, X, Y, Z, colour, look);
end

function disc(parent, c, r, look, m)
%DISC  The translucent disc a spinning propeller sweeps.
a = linspace(0, 2 * pi, m + 1);
a = a(1:end - 1);
grey = [0.72, 0.74, 0.78];
colour = 0.65 * grey + 0.35 * look.accent;
if look.shadow
    shaded_patch(parent, c(1) + r * cos(a), c(2) + r * sin(a), c(3) + 0 * a, colour, look);
    return
end
patch('Parent', parent, 'XData', c(1) + r * cos(a), 'YData', c(2) + r * sin(a), ...
    'ZData', c(3) + 0 * a, 'FaceColor', colour, 'FaceAlpha', look.propAlpha, ...
    'EdgeColor', 0.6 * colour, 'EdgeAlpha', 0.55, 'LineWidth', 0.6, 'FaceLighting', 'none');
end

function blades(parent, c, r, angle, look)
%BLADES  Two slender blades across the disc, drawn half transparent as if blurred.
s = linspace(-0.95, 0.95, 25) * r;
w = 0.004 + 0.016 * sqrt(max(0, 1 - (s / r).^2)) .* (abs(s) > 0.02);
u = [cos(angle); sin(angle)];
v = [-u(2); u(1)];
P = [s .* u + w .* v, fliplr(s .* u - w .* v)];
if look.shadow
    shaded_patch(parent, c(1) + P(1, :), c(2) + P(2, :), c(3) + 0 * P(1, :), ...
        look.carbon, look);
    return
end
patch('Parent', parent, 'XData', c(1) + P(1, :), 'YData', c(2) + P(2, :), ...
    'ZData', c(3) + 0 * P(1, :), 'FaceColor', look.carbon, 'FaceAlpha', 0.55, ...
    'EdgeColor', 'none', 'FaceLighting', 'none');
end

function xy = rounded_square(half, corner, n)
%ROUNDED_SQUARE  Outline (2 x m) of a rectangle with half sides half and round corners.
if isscalar(half)
    half = [half, half];
end
a = linspace(0, pi / 2, max(3, round(n / 4)));
centres = [half(1) - corner, half(2) - corner; -(half(1) - corner), half(2) - corner; ...
    -(half(1) - corner), -(half(2) - corner); half(1) - corner, -(half(2) - corner)];
xy = zeros(2, 0);
for q = 1:4
    t = a + (q - 1) * pi / 2;
    xy = [xy, centres(q, :)' + corner * [cos(t); sin(t)]]; %#ok<AGROW>
end
end

function R = from_z(u)
%FROM_Z  A rotation that turns the z axis onto the unit vector u.
e = [0; 0; 1];
c = dot(e, u);
if c > 1 - 1e-12
    R = eye(3);
elseif c < -1 + 1e-12
    R = diag([1, -1, -1]);
else
    v = cross(e, u);
    K = [0, -v(3), v(2); v(3), 0, -v(1); -v(2), v(1), 0];
    R = eye(3) + K + K * K * (1 - c) / (norm(v)^2);
end
end

function shaded_surface(parent, X, Y, Z, colour, look)
%SHADED_SURFACE  A lit surface, or an unlit translucent one for a shadow.
if look.shadow
    surface('Parent', parent, 'XData', X, 'YData', Y, 'ZData', Z, ...
        'FaceColor', [0.1, 0.1, 0.12], 'FaceAlpha', 0.16, 'EdgeColor', 'none', ...
        'FaceLighting', 'none');
    return
end
surface('Parent', parent, 'XData', X, 'YData', Y, 'ZData', Z, 'FaceColor', colour, ...
    'EdgeColor', 'none', 'FaceLighting', 'gouraud', 'AmbientStrength', 0.45, ...
    'DiffuseStrength', 0.75, 'SpecularStrength', 0.45, 'SpecularExponent', 18, ...
    'BackFaceLighting', 'lit');
end

function shaded_patch(parent, x, y, z, colour, look)
%SHADED_PATCH  A lit flat patch, or an unlit translucent one for a shadow.
if look.shadow
    patch('Parent', parent, 'XData', x, 'YData', y, 'ZData', z, 'FaceColor', [0.1, 0.1, 0.12], ...
        'FaceAlpha', 0.16, 'EdgeColor', 'none', 'FaceLighting', 'none');
    return
end
patch('Parent', parent, 'XData', x, 'YData', y, 'ZData', z, 'FaceColor', colour, ...
    'EdgeColor', 'none', 'FaceLighting', 'gouraud', 'AmbientStrength', 0.45, ...
    'DiffuseStrength', 0.75, 'SpecularStrength', 0.3, 'BackFaceLighting', 'lit');
end
