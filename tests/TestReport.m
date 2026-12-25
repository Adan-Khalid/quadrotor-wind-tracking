classdef TestReport < matlab.unittest.TestCase
    %TESTREPORT  Figure helpers that need no display: resizing, the GIF palette, model poses.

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

    end

end
