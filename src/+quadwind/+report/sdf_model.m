function models = sdf_model(folder, shares)
%SDF_MODEL  The meshes of a simulator model (SDFormat), placed in the model's own frame.
%   M = quadwind.report.sdf_model(folder) reads folder/model.sdf and every mesh its visuals
%   name (COLLADA with quadwind.report.read_collada, STL with stlread), and places each
%   one at its link pose, visual pose and scale. For the PX4 x500 the model frame is x
%   forward, y left, z up, which is the body frame of this repository. Parts of one link
%   with the same colour are merged. M.parts is a struct array with vertices (n x 3, m),
%   faces, colour, rotor (0 for parts fixed to the body; j for the parts of link
%   rotor_<j-1>, which turn with rotor j), hub (3 x 1, a point on that rotor's axis) and
%   blade (true for a rotor part whose visual name does not mention a motor). M.triangles
%   counts the triangles.
%   Colours: the visual's SDF material (Gazebo/DarkGrey, Gazebo/Grey or a diffuse
%   colour) if it has one, else the mesh's own material colour, else mid grey; a textured
%   material takes the mean colour of its texture image, found next to the mesh or in
%   folder/materials/textures. Plane and box visuals are left out.
%   models = quadwind.report.sdf_model(folder, shares) returns one model per entry of
%   shares, keeping about that share of each part's triangles (reducepatch, at least 150
%   per part), so many frames can be drawn quickly. The files are read once.
arguments
    folder
    shares (1, :) double {mustBePositive, mustBeLessThanOrEqual(shares, 1)} = 1
end
folder = char(folder);
pieces = read_pieces(folder);
models = struct('parts', {}, 'triangles', {});
for k = 1:numel(shares)
    reduced = pieces;
    for i = 1:numel(reduced)
        [reduced(i).faces, reduced(i).vertices] = reduce(reduced(i).faces, ...
            reduced(i).vertices, shares(k));
    end
    parts = merge(reduced);
    models(k).parts = parts;
    models(k).triangles = sum(arrayfun(@(p) size(p.faces, 1), parts));
end
end

function pieces = read_pieces(folder)
%READ_PIECES  Every mesh part of every visual, in the model frame, before merging.
doc = xmlread(fullfile(folder, 'model.sdf'));
links = doc.getElementsByTagName('link');
pieces = struct('vertices', {}, 'faces', {}, 'colour', {}, 'rotor', {}, 'hub', {}, ...
    'blade', {});
for i = 0:links.getLength() - 1
    link = links.item(i);
    L = quadwind.report.sdf_pose(child_text(link, 'pose'));
    rotor = 0;
    tok = regexp(char(link.getAttribute('name')), '^rotor_(\d+)$', 'tokens', 'once');
    if ~isempty(tok)
        rotor = str2double(tok{1}) + 1;
    end
    for vis = children(link, 'visual')
        v = vis{1};
        [uri, scale] = mesh_of(v);
        if isempty(uri)
            continue
        end
        T = L * quadwind.report.sdf_pose(child_text(v, 'pose'));
        file = fullfile(folder, regexprep(uri, '^model://[^/]+/', ''));
        sdfColour = material_colour(v);
        for part = read_mesh(file, folder)
            colour = part.colour;
            if ~any(isnan(sdfColour))
                colour = sdfColour;
            end
            X = [part.vertices .* scale, ones(size(part.vertices, 1), 1)] * T';
            piece.vertices = X(:, 1:3);
            piece.faces = part.faces;
            piece.colour = colour;
            piece.rotor = rotor;
            piece.hub = L(1:3, 4);
            piece.blade = rotor > 0 && ~contains(lower(char(v.getAttribute('name'))), 'motor');
            pieces(end + 1) = piece; %#ok<AGROW>
        end
    end
end
if isempty(pieces)
    error('quadwind:report:sdfModel', 'no mesh visuals in %s', fullfile(folder, 'model.sdf'));
end
end

function parts = read_mesh(file, folder)
%READ_MESH  Parts of one mesh file with merged duplicate vertices and a colour each.
[~, ~, ext] = fileparts(file);
switch lower(ext)
    case '.dae'
        parts = quadwind.report.read_collada(file);
        for i = 1:numel(parts)
            if ~isempty(parts(i).texture)
                parts(i).colour = texture_colour(find_texture(parts(i).texture, file, folder));
            end
        end
    case '.stl'
        TR = stlread(file);
        parts = struct('name', file, 'vertices', TR.Points, 'faces', TR.ConnectivityList, ...
            'colour', NaN(1, 3), 'texture', '');
    otherwise
        error('quadwind:report:sdfModel', 'cannot read mesh %s', file);
end
for i = 1:numel(parts)
    if any(isnan(parts(i).colour))
        parts(i).colour = [0.6, 0.6, 0.6];
    end
    [P, ~, j] = unique(parts(i).vertices, 'rows');
    parts(i).vertices = P;
    parts(i).faces = reshape(j(parts(i).faces), size(parts(i).faces));
end
end

function file = find_texture(name, meshFile, folder)
%FIND_TEXTURE  A texture next to the mesh, or in the model's materials/textures folder.
[~, base, ext] = fileparts(name);
candidates = {fullfile(fileparts(meshFile), [base, ext]), ...
    fullfile(folder, 'materials', 'textures', [base, ext])};
for i = 1:numel(candidates)
    if isfile(candidates{i})
        file = candidates{i};
        return
    end
end
error('quadwind:report:sdfModel', 'texture %s not found', name);
end

function c = texture_colour(file)
%TEXTURE_COLOUR  Mean RGB colour of an image file, in [0, 1].
[img, map] = imread(file);
if ~isempty(map)
    img = ind2rgb(img, map);
elseif isinteger(img)
    img = double(img) / double(intmax(class(img)));
end
if size(img, 3) == 1
    img = repmat(img, 1, 1, 3);
end
c = reshape(mean(mean(img(:, :, 1:3), 1), 2), 1, 3);
end

function [uri, scale] = mesh_of(v)
%MESH_OF  Mesh file and scale of a visual; empty uri for other geometry.
uri = '';
scale = [1, 1, 1];
mesh = v.getElementsByTagName('mesh');
if mesh.getLength() == 0
    return
end
uri = child_text(mesh.item(0), 'uri');
s = sscanf(child_text(mesh.item(0), 'scale'), '%f')';
if numel(s) == 3
    scale = s;
end
end

function c = material_colour(v)
%MATERIAL_COLOUR  Colour set by the visual's SDF material, or NaN when it sets none.
c = NaN(1, 3);
mat = children(v, 'material');
if isempty(mat)
    return
end
script = mat{1}.getElementsByTagName('script');
if script.getLength() > 0
    switch child_text(script.item(0), 'name')
        case 'Gazebo/DarkGrey'
            c = [0.175, 0.175, 0.175];
        case 'Gazebo/Grey'
            c = [0.7, 0.7, 0.7];
    end
    return
end
d = sscanf(child_text(mat{1}, 'diffuse'), '%f')';
if numel(d) >= 3
    c = d(1:3);
end
end

function [f, v] = reduce(f, v, share)
%REDUCE  Keep about share of the triangles, but at least 150.
r = min(1, max(share, 150 / size(f, 1)));
if r < 1
    [f, v] = reducepatch(f, v, r);
end
end

function parts = merge(pieces)
%MERGE  One part per rotor, blade flag and colour.
key = [[pieces.rotor]', [pieces.blade]', round(1000 * vertcat(pieces.colour))];
[groups, ~, g] = unique(key, 'rows', 'stable');
parts = struct('vertices', {}, 'faces', {}, 'colour', {}, 'rotor', {}, 'hub', {}, ...
    'blade', {});
for k = 1:size(groups, 1)
    members = pieces(g == k);
    V = zeros(0, 3);
    F = zeros(0, 3);
    for m = members
        F = [F; m.faces + size(V, 1)]; %#ok<AGROW>
        V = [V; m.vertices]; %#ok<AGROW>
    end
    parts(k).vertices = V;
    parts(k).faces = F;
    parts(k).colour = members(1).colour;
    parts(k).rotor = members(1).rotor;
    parts(k).hub = members(1).hub;
    parts(k).blade = members(1).blade;
end
end

function s = child_text(el, tag)
%CHILD_TEXT  Trimmed text of the first direct child with the tag, or ''.
s = '';
c = children(el, tag);
if ~isempty(c)
    s = strtrim(char(c{1}.getTextContent()));
end
end

function c = children(el, tag)
%CHILDREN  Direct child elements of el with the tag, as a cell row.
c = {};
kids = el.getChildNodes();
for i = 0:kids.getLength() - 1
    kid = kids.item(i);
    if kid.getNodeType() == 1 && strcmp(char(kid.getNodeName()), tag)
        c{end + 1} = kid; %#ok<AGROW>
    end
end
end
