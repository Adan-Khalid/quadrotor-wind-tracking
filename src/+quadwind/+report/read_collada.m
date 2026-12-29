function parts = read_collada(file)
%READ_COLLADA  Triangle meshes of a COLLADA (.dae) file, placed by its scene nodes.
%   parts = quadwind.report.read_collada(file) reads each geometry that a node of the
%   file's visual scene instantiates, applies the node transforms (nested nodes multiply;
%   a COLLADA <matrix> is written row by row) and the file's unit (metres per unit), and
%   turns a Y-up file into z up. parts is a struct array with name, vertices (n x 3, m),
%   faces (m x 3, one-based), colour (1 x 3, the material's diffuse colour; NaN for a
%   textured material) and texture (the image file of a textured material, otherwise '').
%   Only <triangles> blocks are read; a mesh with <polylist> or <polygons> raises an error.
doc = xmlread(file);
root = doc.getDocumentElement();
A = up_and_unit(root);
ctx.geometries = by_id(root, 'geometry');
ctx.looks = material_looks(root);
scenes = root.getElementsByTagName('visual_scene');
if scenes.getLength() == 0
    error('quadwind:report:collada', '%s has no visual scene', file);
end
parts = walk(scenes.item(0), A, ctx);
end

function A = up_and_unit(root)
%UP_AND_UNIT  Transform from file units and up axis to metres with z up.
unit = 1;
el = root.getElementsByTagName('unit');
if el.getLength() > 0
    value = str2double(char(el.item(0).getAttribute('meter')));
    if isfinite(value) && value > 0
        unit = value;
    end
end
up = 'Z_UP';
el = root.getElementsByTagName('up_axis');
if el.getLength() > 0
    up = strtrim(char(el.item(0).getTextContent()));
end
switch up
    case 'Z_UP'
        A = eye(4);
    case 'Y_UP'
        A = [1, 0, 0, 0; 0, 0, -1, 0; 0, 1, 0, 0; 0, 0, 0, 1];
    otherwise
        error('quadwind:report:collada', 'up axis %s is not supported', up);
end
A = A * diag([unit, unit, unit, 1]);
end

function parts = walk(el, M, ctx)
%WALK  Geometry under a scene element: child nodes multiply their transforms into M.
parts = empty_parts();
kids = el.getChildNodes();
for i = 0:kids.getLength() - 1
    kid = kids.item(i);
    if kid.getNodeType() ~= 1
        continue
    end
    switch char(kid.getNodeName())
        case 'node'
            parts = [parts, walk(kid, M * local_transform(kid), ctx)]; %#ok<AGROW>
        case 'instance_geometry'
            key = strip_hash(char(kid.getAttribute('url')));
            if isKey(ctx.geometries, key)
                parts = [parts, geometry_parts(ctx.geometries(key), M, bindings(kid), ...
                    ctx)]; %#ok<AGROW>
            end
    end
end
end

function T = local_transform(node)
%LOCAL_TRANSFORM  Product of a node's matrix, translate, rotate and scale elements, in order.
T = eye(4);
kids = node.getChildNodes();
for i = 0:kids.getLength() - 1
    kid = kids.item(i);
    if kid.getNodeType() ~= 1
        continue
    end
    switch char(kid.getNodeName())
        case 'matrix'
            v = numbers(kid);
            T = T * reshape(v, 4, 4)';
        case 'translate'
            v = numbers(kid);
            T = T * [eye(3), v(:); 0, 0, 0, 1];
        case 'scale'
            v = numbers(kid);
            T = T * diag([v(:)', 1]);
        case 'rotate'
            v = numbers(kid);
            T = T * [axis_angle(v(1:3), v(4) * pi / 180), zeros(3, 1); 0, 0, 0, 1];
    end
end
end

function parts = geometry_parts(g, M, binds, ctx)
%GEOMETRY_PARTS  One part per <triangles> block of a geometry, placed with M.
parts = empty_parts();
mesh = children(g, 'mesh');
if isempty(mesh)
    return
end
mesh = mesh{1};
if ~isempty(children(mesh, 'polylist')) || ~isempty(children(mesh, 'polygons'))
    error('quadwind:report:collada', '%s uses polygons; only triangles are read', ...
        char(g.getAttribute('id')));
end
sources = containers.Map('KeyType', 'char', 'ValueType', 'any');
for s = children(mesh, 'source')
    sources(char(s{1}.getAttribute('id'))) = s{1};
end
positions = containers.Map('KeyType', 'char', 'ValueType', 'char');
for v = children(mesh, 'vertices')
    for in = children(v{1}, 'input')
        if strcmp(char(in{1}.getAttribute('semantic')), 'POSITION')
            positions(char(v{1}.getAttribute('id'))) = strip_hash(char(in{1}.getAttribute( ...
                'source')));
        end
    end
end
name = char(g.getAttribute('name'));
if isempty(name)
    name = char(g.getAttribute('id'));
end
for tri = children(mesh, 'triangles')
    t = tri{1};
    [vOffset, stride, src] = triangle_inputs(t);
    if isKey(positions, src)
        src = positions(src);
    end
    P = source_points(sources(src));
    p = children(t, 'p');
    idx = numbers(p{1});
    F = reshape(idx(vOffset + 1:stride:end) + 1, 3, [])';
    [used, ~, j] = unique(F(:));
    X = [P(used, :), ones(numel(used), 1)] * M';
    part.name = name;
    part.vertices = X(:, 1:3);
    part.faces = reshape(j, size(F));
    look = struct('colour', [0.6, 0.6, 0.6], 'texture', '');
    key = char(t.getAttribute('material'));
    if isKey(binds, key)
        key = binds(key);
    end
    if isKey(ctx.looks, key)
        look = ctx.looks(key);
    end
    part.colour = look.colour;
    part.texture = look.texture;
    parts(end + 1) = part; %#ok<AGROW>
end
end

function [vOffset, stride, source] = triangle_inputs(t)
%TRIANGLE_INPUTS  Offset and source of the VERTEX input, and the index stride.
offsets = 0;
vOffset = NaN;
source = '';
for in = children(t, 'input')
    o = str2double(char(in{1}.getAttribute('offset')));
    offsets(end + 1) = o; %#ok<AGROW>
    if strcmp(char(in{1}.getAttribute('semantic')), 'VERTEX')
        vOffset = o;
        source = strip_hash(char(in{1}.getAttribute('source')));
    end
end
if isnan(vOffset)
    error('quadwind:report:collada', 'a triangles block has no VERTEX input');
end
stride = max(offsets) + 1;
end

function P = source_points(src)
%SOURCE_POINTS  The x, y, z columns of a float_array source.
v = numbers(src.getElementsByTagName('float_array').item(0));
stride = 3;
acc = src.getElementsByTagName('accessor');
if acc.getLength() > 0
    s = str2double(char(acc.item(0).getAttribute('stride')));
    if isfinite(s) && s > 0
        stride = s;
    end
end
P = reshape(v, stride, [])';
P = P(:, 1:3);
end

function looks = material_looks(root)
%MATERIAL_LOOKS  Map from material id to its diffuse colour or texture file.
effects = by_id(root, 'effect');
images = by_id(root, 'image');
looks = containers.Map('KeyType', 'char', 'ValueType', 'any');
list = root.getElementsByTagName('material');
for i = 0:list.getLength() - 1
    m = list.item(i);
    look = struct('colour', [0.6, 0.6, 0.6], 'texture', '');
    inst = children(m, 'instance_effect');
    if ~isempty(inst)
        key = strip_hash(char(inst{1}.getAttribute('url')));
        if isKey(effects, key)
            look = effect_look(effects(key), images);
        end
    end
    looks(char(m.getAttribute('id'))) = look;
end
end

function look = effect_look(effect, images)
%EFFECT_LOOK  Diffuse colour of an effect, or the image file of its diffuse texture.
look = struct('colour', [0.6, 0.6, 0.6], 'texture', '');
diffuse = effect.getElementsByTagName('diffuse');
if diffuse.getLength() == 0
    return
end
d = diffuse.item(0);
colour = children(d, 'color');
if ~isempty(colour)
    v = numbers(colour{1});
    look.colour = v(1:3)';
    return
end
tex = children(d, 'texture');
if isempty(tex)
    return
end
look.colour = NaN(1, 3);
look.texture = texture_file(effect, char(tex{1}.getAttribute('texture')), images);
end

function name = texture_file(effect, sampler, images)
%TEXTURE_FILE  Image file behind a texture: sampler, then surface, then image.
params = containers.Map('KeyType', 'char', 'ValueType', 'any');
list = effect.getElementsByTagName('newparam');
for i = 0:list.getLength() - 1
    params(char(list.item(i).getAttribute('sid'))) = list.item(i);
end
imageId = sampler;
if isKey(params, sampler)
    surface = first_text(params(sampler), 'source');
    if isKey(params, surface)
        imageId = first_text(params(surface), 'init_from');
    end
end
name = '';
if isKey(images, imageId)
    name = first_text(images(imageId), 'init_from');
elseif images.Count == 1
    v = values(images);
    name = first_text(v{1}, 'init_from');
end
end

function s = first_text(el, tag)
%FIRST_TEXT  Trimmed text of the first descendant with the tag, or ''.
s = '';
list = el.getElementsByTagName(tag);
if list.getLength() > 0
    s = strtrim(char(list.item(0).getTextContent()));
end
end

function map = by_id(root, tag)
%BY_ID  Map from id to element for every element with the tag.
map = containers.Map('KeyType', 'char', 'ValueType', 'any');
list = root.getElementsByTagName(tag);
for i = 0:list.getLength() - 1
    el = list.item(i);
    map(char(el.getAttribute('id'))) = el;
end
end

function map = bindings(inst)
%BINDINGS  Map from material symbol to material id for one instance_geometry.
map = containers.Map('KeyType', 'char', 'ValueType', 'char');
list = inst.getElementsByTagName('instance_material');
for i = 0:list.getLength() - 1
    m = list.item(i);
    map(char(m.getAttribute('symbol'))) = strip_hash(char(m.getAttribute('target')));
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

function v = numbers(el)
%NUMBERS  The numbers in an element's text, as a column.
v = sscanf(char(el.getTextContent()), '%f');
end

function s = strip_hash(s)
%STRIP_HASH  A URL fragment '#id' as 'id'.
if startsWith(s, '#')
    s = s(2:end);
end
end

function R = axis_angle(u, a)
%AXIS_ANGLE  Rotation by angle a (rad) about the axis u.
u = u(:) / norm(u);
K = [0, -u(3), u(2); u(3), 0, -u(1); -u(2), u(1), 0];
R = eye(3) + sin(a) * K + (1 - cos(a)) * (K * K);
end

function p = empty_parts()
%EMPTY_PARTS  A 0 x 0 struct array with the part fields.
p = struct('name', {}, 'vertices', {}, 'faces', {}, 'colour', {}, 'texture', {});
end
