classdef TestReport < matlab.unittest.TestCase
    %TESTREPORT  Figure helpers that need no display: image resizing and the GIF palette.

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

    end

end
