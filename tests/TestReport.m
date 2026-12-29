classdef TestReport < matlab.unittest.TestCase
    %TESTREPORT  Figure helpers that need no display: resizing, the GIF palette, model poses,
    %   file hashes and reading the simulator model's files (COLLADA, STL, SDFormat).

    methods (TestClassSetup)

        function setup(~)
            root = fileparts(fileparts(mfilename('fullpath')));
            addpath(fullfile(root, 'src'));
        end

    end

    methods (Test)

        function resizeGivesTheExactSize(tc)
            img = uint8(randi([0, 255], 37, 53, 3));
            out = quadwind.report.resize_image(img, 640, 1280);
            tc.verifySize(out, [640, 1280, 3]);
            tc.verifyClass(out, 'uint8');
        end

        function resizeKeepsAFlatColour(tc)
            img = repmat(reshape(uint8([42, 120, 214]), 1, 1, 3), 20, 30);
            out = quadwind.report.resize_image(img, 7, 11);
            tc.verifyEqual(out, repmat(reshape(uint8([42, 120, 214]), 1, 1, 3), 7, 11));
        end

        function paletteFitsAGifAndHoldsTheStyleColours(tc)
            S = quadwind.report.style();
            map = quadwind.report.gif_palette(S);
            tc.verifyLessThanOrEqual(size(map, 1), 256);
            tc.verifyTrue(all(map(:) >= 0 & map(:) <= 1));
            named = [vertcat(S.ctrl.color); S.limit; S.surface];
            tc.verifyTrue(all(ismember(named, map, 'rows')));
        end

        function poseMatrixPlacesAndFlattensTheModel(tc)
            R = quadwind.vehicle.quat_to_rot(quadwind.vehicle.euler_to_quat([0.3; -0.2; 1.1]));
            p = [1; -2; 10];
            r = [0.174; -0.174; 0.06];
            M = quadwind.report.pose_matrix(p, R, 2.5);
            q = M * [r; 1];
            tc.verifyEqual(q(1:3), p + 2.5 * R * r, 'AbsTol', 1e-12);
            M = quadwind.report.pose_matrix(p, R, 2.5, 8.4);
            q = M * [r; 1];
            placed = p + 2.5 * R * r;
            tc.verifyEqual(q(1:2), placed(1:2), 'AbsTol', 1e-12);
            tc.verifyEqual(q(3), 8.4, 'AbsTol', 1e-2);
        end

        function paletteKeepsExtraColours(tc)
            S = quadwind.report.style();
            extra = mod((1:64)' * [0.137, 0.291, 0.443], 1);
            map = quadwind.report.gif_palette(S, extra);
            tc.verifyLessThanOrEqual(size(map, 1), 256);
            tc.verifyTrue(all(ismember(extra, map, 'rows')));
            tc.verifyTrue(all(ismember([vertcat(S.ctrl.color); S.limit], map, 'rows')));
        end

        function digestsMatchKnownValues(tc)
            file = [tempname, '.txt'];
            fid = fopen(file, 'w');
            fwrite(fid, uint8(['hello', 10]));
            fclose(fid);
            cleanup = onCleanup(@() delete(file));
            tc.verifyEqual(quadwind.util.digest_file(file, 'md5'), ...
                'b1946ac92492d2347c6235b4d2611184');
            tc.verifyEqual(quadwind.util.digest_file(file, 'git_blob_sha1'), ...
                'ce013625030ba8dba906f756967f9e9ca394464a');
            tc.verifyEqual(quadwind.util.digest_file(file, 'sha256'), ...
                '5891b5b522d5df086d0ff0b110fbd9d21bb4fc7163af34d08286a2e846f6be03');
            % A file that already matches is used as it is, without a download.
            got = quadwind.report.fetch_resource('https://example.invalid/hello.txt', file, 6, ...
                'md5', 'b1946ac92492d2347c6235b4d2611184');
            tc.verifyEqual(got, file);
        end

        function colladaReaderAppliesNodesUnitAndMaterials(tc)
            folder = tempname;
            mkdir(folder);
            cleanup = onCleanup(@() rmdir(folder, 's'));
            file = fullfile(folder, 'square.dae');
            write_text(file, square_dae('Z_UP'));
            parts = quadwind.report.read_collada(file);
            tc.verifyNumElements(parts, 2);
            % cm to m, inner row-major matrix (scale 2, shift 10 cm), outer shift (1, 2, 3) m.
            tc.verifyEqual(sortrows(parts(1).vertices), ...
                sortrows([1.1, 2, 3; 3.1, 2, 3; 3.1, 4, 3]), 'AbsTol', 1e-12);
            tc.verifyEqual(sort(parts(1).faces), [1, 2, 3]);
            tc.verifyEqual(parts(1).colour, [0.8, 0.1, 0.2]);
            tc.verifyEqual(parts(1).texture, '');
            tc.verifyTrue(all(isnan(parts(2).colour)));
            tc.verifyEqual(parts(2).texture, 'tex.png');
            write_text(file, square_dae('Y_UP'));
            parts = quadwind.report.read_collada(file);
            tc.verifyEqual(sortrows(parts(1).vertices), ...
                sortrows([1.1, -3, 2; 3.1, -3, 2; 3.1, -3, 4]), 'AbsTol', 1e-12);
        end

        function sdfPoseTurnsRollThenPitchThenYaw(tc)
            tc.verifyEqual(quadwind.report.sdf_pose(''), eye(4));
            T = quadwind.report.sdf_pose('1 2 3 0 0 1.5707963267948966');
            tc.verifyEqual(T * [1; 0; 0; 1], [1; 3; 3; 1], 'AbsTol', 1e-12);
            % Roll first: y turns to z, and the yaw after it leaves z alone.
            T = quadwind.report.sdf_pose('0 0 0 1.5707963267948966 0 1.5707963267948966');
            tc.verifyEqual(T(1:3, 1:3) * [0; 1; 0], [0; 0; 1], 'AbsTol', 1e-12);
        end

        function sdfModelPlacesEveryVisual(tc)
            folder = tempname;
            mkdir(fullfile(folder, 'meshes'));
            mkdir(fullfile(folder, 'materials', 'textures'));
            cleanup = onCleanup(@() rmdir(folder, 's'));
            write_text(fullfile(folder, 'meshes', 'square.dae'), square_dae('Z_UP'));
            stlwrite(triangulation([1, 2, 3], [0, 0, 0; 1, 0, 0; 0, 1, 0]), ...
                fullfile(folder, 'meshes', 'blade.stl'));
            tex = uint8(cat(3, [0, 255; 255, 0], [51, 51; 51, 51], [0, 0; 0, 0]));
            imwrite(tex, fullfile(folder, 'materials', 'textures', 'tex.png'));
            write_text(fullfile(folder, 'model.sdf'), mini_sdf());
            models = quadwind.report.sdf_model(folder, [1, 0.5]);
            tc.verifyNumElements(models, 2);
            P = models(1).parts;
            tc.verifyEqual([P.rotor], [0, 0, 1, 1, 1]);
            tc.verifyEqual([P.blade], [false, false, true, false, false]);
            % Base visual: raised 0.5 m and turned half a revolution about z.
            tc.verifyEqual(sortrows(P(1).vertices), ...
                sortrows([-1.1, -2, 3.5; -3.1, -2, 3.5; -3.1, -4, 3.5]), 'AbsTol', 1e-12);
            tc.verifyEqual(P(1).colour, [0.8, 0.1, 0.2]);
            tc.verifyEqual(P(2).colour, [0.5, 0.2, 0], 'AbsTol', 1e-12);
            % Blade: scaled by 0.5, lifted 0.01 m on its link at (0.2, -0.2, 0.06).
            tc.verifyEqual(sortrows(P(3).vertices), ...
                sortrows([0.2, -0.2, 0.07; 0.7, -0.2, 0.07; 0.2, 0.3, 0.07]), 'AbsTol', 1e-6);
            tc.verifyEqual(P(3).colour, [0.175, 0.175, 0.175]);
            tc.verifyEqual(P(3).hub, [0.2; -0.2; 0.06]);
            tc.verifyEqual(models(2).triangles, models(1).triangles);
        end

        function spinAndArrowMatrices(tc)
            hub = [0.2; -0.2; 0.06];
            T = quadwind.report.spin_matrix(hub, pi / 2);
            tc.verifyEqual(T * [hub; 1], [hub; 1], 'AbsTol', 1e-12);
            tc.verifyEqual(T * [hub + [1; 0; 0]; 1], [hub + [0; 1; 0]; 1], 'AbsTol', 1e-12);
            sc = struct('arrowStart', [1; 2; 3], 'arrowYaw', pi / 2);
            T = quadwind.report.arrow_matrix(sc, 2);
            tc.verifyEqual(T * [1; 0; 0; 1], [1; 4; 3; 1], 'AbsTol', 1e-12);
        end

    end

end

function write_text(file, text)
    %WRITE_TEXT  Write a char array to a file.
    fid = fopen(file, 'w');
    fwrite(fid, text, 'char');
    fclose(fid);
end

function s = square_dae(up)
    %SQUARE_DAE  A small COLLADA file: a square in cm as two triangles, one red, one textured,
    %   under two nested nodes, the inner one with a row-major matrix.
    xml = { ...
        '<?xml version="1.0" encoding="utf-8"?>'
        '<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">'
        sprintf('<asset><unit name="centimetre" meter="0.01"/><up_axis>%s</up_axis></asset>', up)
        ['<library_images><image id="tex_png"><init_from>tex.png</init_from></image>', ...
        '</library_images>']
        '<library_effects>'
        ['<effect id="red-effect"><profile_COMMON><technique sid="common"><lambert><diffuse>', ...
        '<color sid="diffuse">0.8 0.1 0.2 1</color></diffuse></lambert></technique>', ...
        '</profile_COMMON></effect>']
        ['<effect id="tex-effect"><profile_COMMON><newparam sid="tex_png-surface">', ...
        '<surface type="2D"><init_from>tex_png</init_from></surface></newparam>', ...
        '<newparam sid="tex_png-sampler"><sampler2D><source>tex_png-surface</source>', ...
        '</sampler2D></newparam><technique sid="common"><lambert><diffuse>', ...
        '<texture texture="tex_png-sampler" texcoord="UVMap"/></diffuse></lambert>', ...
        '</technique></profile_COMMON></effect>']
        '</library_effects>'
        ['<library_materials><material id="red-material"><instance_effect url="#red-effect"/>', ...
        '</material><material id="tex-material">', ...
        '<instance_effect url="#tex-effect"/></material>', ...
        '</library_materials>']
        '<library_geometries><geometry id="square-mesh" name="square"><mesh>'
        ['<source id="square-positions"><float_array id="square-positions-array" count="12">', ...
        '0 0 0 100 0 0 100 100 0 0 100 0</float_array><technique_common>', ...
        '<accessor source="#square-positions-array" count="4" stride="3"/>', ...
        '</technique_common></source>']
        ['<source id="square-normals"><float_array id="square-normals-array" count="3">0 0 1', ...
        '</float_array><technique_common><accessor source="#square-normals-array" count="1" ', ...
        'stride="3"/></technique_common></source>']
        ['<vertices id="square-vertices">', ...
        '<input semantic="POSITION" source="#square-positions"/>', ...
        '</vertices>']
        ['<triangles material="red-material" count="1"><input semantic="VERTEX" ', ...
        'source="#square-vertices" offset="0"/><input semantic="NORMAL" ', ...
        'source="#square-normals" offset="1"/><p>0 0 1 0 2 0</p></triangles>']
        ['<triangles material="tex-material" count="1"><input semantic="VERTEX" ', ...
        'source="#square-vertices" offset="0"/><input semantic="NORMAL" ', ...
        'source="#square-normals" offset="1"/><p>0 0 2 0 3 0</p></triangles>']
        '</mesh></geometry></library_geometries>'
        '<library_visual_scenes><visual_scene id="Scene">'
        '<node id="outer"><translate>100 200 300</translate>'
        '<node id="inner"><matrix>2 0 0 10 0 2 0 0 0 0 2 0 0 0 0 1</matrix>'
        ['<instance_geometry url="#square-mesh"><bind_material><technique_common>', ...
        '<instance_material symbol="red-material" target="#red-material"/>', ...
        '<instance_material symbol="tex-material" target="#tex-material"/>', ...
        '</technique_common></bind_material></instance_geometry>']
        '</node></node>'
        '<node id="lamp"><matrix>1 0 0 5 0 1 0 0 0 0 1 0 0 0 0 1</matrix></node>'
        '</visual_scene></library_visual_scenes>'
        '<scene><instance_visual_scene url="#Scene"/></scene>'
        '</COLLADA>'};
    s = strjoin(xml', newline);
end

function s = mini_sdf()
    %MINI_SDF  A two-link model: a body with a mesh and a plane, one rotor with a blade and a bell.
    xml = { ...
        '<?xml version="1.0"?>'
        '<sdf version="1.9"><model name="mini">'
        '<link name="base_link">'
        '<visual name="base_visual"><pose>0 0 0.5 0 0 3.141592653589793</pose>'
        '<geometry><mesh><uri>model://mini/meshes/square.dae</uri><scale>1 1 1</scale></mesh>'
        '</geometry></visual>'
        ['<visual name="label"><geometry><plane><normal>0 0 1</normal><size>1 1</size></plane>', ...
        '</geometry></visual>']
        '</link>'
        '<link name="rotor_0"><pose>0.2 -0.2 0.06 0 0 0</pose>'
        '<visual name="rotor_0_visual"><pose>0 0 0.01 0 0 0</pose>'
        '<geometry><mesh><uri>model://mini/meshes/blade.stl</uri><scale>0.5 0.5 0.5</scale></mesh>'
        '</geometry><material><script><name>Gazebo/DarkGrey</name></script></material></visual>'
        ['<visual name="rotor_0_visual_motor_bell"><geometry><mesh>', ...
        '<uri>model://mini/meshes/square.dae</uri></mesh></geometry></visual>']
        '</link>'
        '</model></sdf>'};
    s = strjoin(xml', newline);
end
