classdef TestResume < matlab.unittest.TestCase
    %TESTRESUME  Saved flights are reused only when the same flight code made them.

    properties
        Folder
        Stamp
    end

    methods (TestClassSetup)

        function setup(~)
            root = fileparts(fileparts(mfilename('fullpath')));
            addpath(fullfile(root, 'src'));
        end

    end

    methods (TestMethodSetup)

        function published_tables(tc)
            fixture = tc.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            tc.Folder = fullfile(fixture.Folder, 'reports', 'tuning');
            tc.Stamp = fullfile(fixture.Folder, 'state', 'flights_tuning.json');
            mkdir(tc.Folder);
            for name = {'flights.csv', 'evals.csv', 'summary.csv'}
                write_text(fullfile(tc.Folder, name{1}), 'seed\n201\n');
            end
        end

    end

    methods (Test)

        function freshCopyFliesEverythingAgain(tc)
            kept = quadwind.util.keep_flights(tc.Folder, tc.Stamp, 'aa', false, '');
            tc.verifyFalse(kept);
            tc.verifyFalse(isfile(fullfile(tc.Folder, 'flights.csv')));
            tc.verifyFalse(isfile(fullfile(tc.Folder, 'evals.csv')));
            tc.verifyTrue(isfile(fullfile(tc.Folder, 'summary.csv')));
        end

        function interruptedRunGoesOn(tc)
            quadwind.util.keep_flights(tc.Folder, tc.Stamp, 'aa', false, '');
            write_text(fullfile(tc.Folder, 'flights.csv'), 'seed\n201\n');
            tc.verifyTrue(quadwind.util.keep_flights(tc.Folder, tc.Stamp, 'aa', false, ''));
            tc.verifyTrue(isfile(fullfile(tc.Folder, 'flights.csv')));
        end

        function changedCodeOrForceFliesAgain(tc)
            quadwind.util.keep_flights(tc.Folder, tc.Stamp, 'aa', false, '');
            for again = {'bb', false; 'bb', true}'
                write_text(fullfile(tc.Folder, 'flights.csv'), 'seed\n201\n');
                tc.verifyFalse(quadwind.util.keep_flights(tc.Folder, tc.Stamp, again{1}, ...
                    again{2}, ''));
                tc.verifyFalse(isfile(fullfile(tc.Folder, 'flights.csv')));
            end
        end

        function tableMissingFromTheCheckpointIsNotOurs(tc)
            quadwind.util.keep_flights(tc.Folder, tc.Stamp, 'aa', false, '');
            saved = fullfile(fileparts(tc.Stamp), 'saved');
            mkdir(saved);
            write_text(fullfile(saved, 'evals.csv'), 'seed\n1\n');
            write_text(fullfile(tc.Folder, 'evals.csv'), 'seed\n1\n');
            write_text(fullfile(tc.Folder, 'flights.csv'), 'seed\n201\n');
            tc.verifyTrue(quadwind.util.keep_flights(tc.Folder, tc.Stamp, 'aa', false, saved));
            tc.verifyTrue(isfile(fullfile(tc.Folder, 'evals.csv')));
            tc.verifyFalse(isfile(fullfile(tc.Folder, 'flights.csv')));
        end

        function stepAfterAFailedOneIsNotMarkedDone(tc)
            marker = fullfile(fileparts(tc.Stamp), 'desat.json');
            mkdir(fileparts(marker));
            tc.verifyFalse(quadwind.util.step_marker('write', marker, '', 'aa', 'full', ...
                {'stress'}));
            tc.verifyFalse(quadwind.util.step_marker('done', marker, '', 'aa'));
            tc.verifyTrue(quadwind.util.step_marker('write', marker, '', 'aa', 'full', {}));
            tc.verifyTrue(quadwind.util.step_marker('done', marker, '', 'aa'));
            tc.verifyFalse(quadwind.util.step_marker('done', marker, '', 'bb'));
        end

        function startingAStepRemovesItsMarkerAndTheSavedCopy(tc)
            marker = fullfile(fileparts(tc.Stamp), 'desat.json');
            saved = fullfile(fileparts(tc.Stamp), 'saved', 'desat.json');
            write_text(marker, '{}');
            write_text(saved, '{}');
            quadwind.util.step_marker('clear', marker, saved);
            tc.verifyFalse(isfile(marker) || isfile(saved));
            quadwind.util.step_marker('clear', marker, '');
        end

        function settingsChangeTheFlightHashAndDrawingDoesNot(tc)
            root = fileparts(tc.Stamp);
            files = {'src/a.m', 'src/+report/b.m', 'experiments/make_figures.m', ...
                'experiments/e2.m', 'config/wind.json', 'config/visuals.json', ...
                'design/d.m', 'tests/TestA.m', 'run_all.m'};
            decides = [true, false, false, true, true, false, true, false, false];
            for i = 1:numel(files)
                write_text(fullfile(root, files{i}), 'one');
            end
            for i = 1:numel(files)
                before = {quadwind.util.code_hash(root, 'flights'), ...
                    quadwind.util.code_hash(root, 'all')};
                write_text(fullfile(root, files{i}), sprintf('two %d', i));
                tc.verifyEqual(~strcmp(before{1}, quadwind.util.code_hash(root, 'flights')), ...
                    decides(i), files{i});
                tc.verifyNotEqual(before{2}, quadwind.util.code_hash(root, 'all'), files{i});
            end
        end

    end
end

function write_text(file, text)
    %WRITE_TEXT  Write a short text, making its folder first.
    if ~isfolder(fileparts(file))
        mkdir(fileparts(file));
    end
    fid = fopen(file, 'w');
    fprintf(fid, text);
    fclose(fid);
end
