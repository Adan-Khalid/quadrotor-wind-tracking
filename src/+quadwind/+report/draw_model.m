function h = draw_model(ax, M, opts)
%DRAW_MODEL  Draw a model from quadwind.report.sdf_model, ready to be placed and spun.
%   h = quadwind.report.draw_model(ax, M) draws the parts of M as lit patches under one
%   hgtransform h.body, so one matrix places the whole model:
%   h.body.Matrix = quadwind.report.pose_matrix(p, R, scale). The parts of rotor j sit
%   under their own hgtransform h.rotors{j}, which turns them about the rotor axis through
%   h.hubs(:, j): h.rotors{j}.Matrix = quadwind.report.spin_matrix(h.hubs(:, j), angle).
%   Options (name-value): 'shadow' (false) draws every part in one dark, translucent,
%   unlit colour, for a shadow placed with a flattening matrix; 'bladeAlpha' opacity of
%   the propeller blades (0.8); 'lighting' of the patches ('flat', so the hard edges of
%   the CAD meshes are not smoothed over).
arguments
    ax
    M struct
    opts.shadow (1, 1) logical = false
    opts.bladeAlpha (1, 1) double = 0.8
    opts.lighting = 'flat'
end
h.body = hgtransform('Parent', ax);
nRotors = max([M.parts.rotor, 0]);
h.rotors = cell(1, nRotors);
h.hubs = zeros(3, nRotors);
for j = 1:nRotors
    h.rotors{j} = hgtransform('Parent', h.body);
    inRotor = find([M.parts.rotor] == j, 1);
    h.hubs(:, j) = M.parts(inRotor).hub;
end
for i = 1:numel(M.parts)
    P = M.parts(i);
    parent = h.body;
    if P.rotor > 0
        parent = h.rotors{P.rotor};
    end
    if opts.shadow
        patch('Parent', parent, 'Faces', P.faces, 'Vertices', P.vertices, ...
            'FaceColor', [0.08, 0.08, 0.06], 'FaceAlpha', 0.1, 'EdgeColor', 'none', ...
            'FaceLighting', 'none');
        continue
    end
    alpha = 1;
    if P.blade
        alpha = opts.bladeAlpha;
    end
    patch('Parent', parent, 'Faces', P.faces, 'Vertices', P.vertices, 'FaceColor', P.colour, ...
        'FaceAlpha', alpha, 'EdgeColor', 'none', 'FaceLighting', opts.lighting, ...
        'AmbientStrength', 0.45, 'DiffuseStrength', 0.75, 'SpecularStrength', 0.35, ...
        'SpecularExponent', 15, 'BackFaceLighting', 'lit');
end
end
