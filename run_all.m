function run_all(mode, opts)
%RUN_ALL  Run the project end to end: design table, tests, experiments, results zip.
%   run_all('quick') checks everything in a few minutes: the design and pole tables,
%   every test, the three controllers in still air, the gust experiment at
%   two amplitudes, the stress case (faster laps), the payload, desaturation, mass-error,
%   tuning and compute experiments, all on tuning seeds only (the scoring seeds stay unseen
%   until the full run). Results go to reports/quick/ (a smoke run,
%   not the published numbers) and into qwt_quick_results.zip.
%   run_all('full') runs the tests and the experiments with the settings of
%   config/*.json into reports/, packed into qwt_full_results.zip.
%
%   A failed design or test step stops the run. Any later step that fails is logged, the
%   other steps still run, and the run ends with an error. The last step writes
%   run_check.txt next to the results: every step finished, every test passed, every
%   expected table, figure and README picture exists, and in calm air no motor reached
%   a limit and the MPC flew exactly like the LQR. The log ends with RUN CHECK: PASS or
%   RUN CHECK: FAIL.
%
%   Each step is resumable: when it finishes it writes a marker
%   (reports/state/<mode>/<step>.json) holding a hash of the code and configs, and a later
%   run skips a step whose marker matches. After a failed step the later ones still run but
%   leave no marker, so the next call repeats them with complete tables. The experiments
%   also resume flight by flight, but only from flights made by the same flight code and
%   settings: after a change to either, or in a fresh copy of the repository, every flight
%   is flown again (quadwind.util.keep_flights). reports/logs/progress_<mode>.csv gets one
%   row per step with its status and duration; reports/logs/run_<mode>.txt keeps the full
%   log.
%
%   Options (name-value):
%     'force'       cell of step names to run again, flights included ({'all'} for every
%                   step)
%     'checkpoint'  folder that keeps a copy of finished results, so a new session with a
%                   fresh copy of the code continues from there; 'auto' (default) uses
%                   /MATLAB Drive/qwt_ckpt in MATLAB Online and none elsewhere; '' is off
%   Needs base MATLAB and, for the MPC, the Optimization Toolbox (quadprog).
arguments
    mode {mustBeMember(mode, {'quick', 'full'})} = 'quick'
    opts.force cell = {}
    opts.checkpoint (1, :) char = 'auto'
end
root = fileparts(mfilename('fullpath'));
addpath(fullfile(root, 'src'), fullfile(root, 'experiments'), fullfile(root, 'design'));
codeHash = quadwind.util.code_hash(root, 'all');
flightHash = quadwind.util.code_hash(root, 'flights');
zipFolder = opts.checkpoint;
if strcmp(zipFolder, 'auto')
    zipFolder = '';
    if quadwind.util.online()
        zipFolder = fullfile('/MATLAB Drive', 'qwt_ckpt');
    end
end
ckpt = '';
if ~isempty(zipFolder)
    ckpt = fullfile(zipFolder, mode, flightHash(1:12));
end
setappdata(0, 'quadwind_checkpoint', ckpt);
restored = quadwind.util.checkpoint_restore(ckpt);
previousThreads = maxNumCompThreads(1);
restorer = onCleanup(@() reset_session(previousThreads));

if strcmp(mode, 'quick')
    outRoot = fullfile(root, 'reports', 'quick');
else
    outRoot = fullfile(root, 'reports');
end
logDir = fullfile(root, 'reports', 'logs');
stateDir = fullfile(root, 'reports', 'state', mode);
for item = {outRoot, logDir, stateDir}
    if ~isfolder(item{1})
        mkdir(item{1});
    end
end
diary(fullfile(logDir, ['run_', mode, '.txt']));
diaryOff = onCleanup(@() diary('off'));
fprintf('\n=== run_all(''%s'') started %s, MATLAB %s, 1 computation thread ===\n', mode, ...
    char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss')), version('-release'));
if restored > 0
    fprintf('restored %d files from the checkpoint folder\n', restored);
end
fprintf('code and config hash %s, flight code and settings %s\n', codeHash(1:16), ...
    flightHash(1:12));

C = quadwind.util.config();
steps = {'design', 'tests', 'calm', 'gust', 'stress', 'payload', 'desat', 'model_error', ...
    'mass_desat', 'tuning', 'gust_timing', 'many_seeds', 'compute', 'figures', 'pack'};
flightSteps = struct('gust', 'gust_sweep', 'stress', 'stress', 'payload', 'payload', ...
    'desat', 'desat', 'model_error', 'model_error', 'tuning', 'tuning', ...
    'mass_desat', 'mass_desat', 'gust_timing', 'gust_timing', ...
    'many_seeds', 'many_seeds');
ctx = struct('root', root, 'outRoot', outRoot, 'mode', mode, 'C', C, 'payload', NaN, ...
    'zipFolder', zipFolder);
ctx.failed = {};
ctx.checkPassed = false;
for i = 1:numel(steps)
    name = steps{i};
    marker = fullfile(stateDir, [name, '.json']);
    savedMarker = '';
    if ~isempty(ckpt)
        savedMarker = fullfile(ckpt, relative(root, marker));
    end
    forced = any(strcmp(opts.force, name)) || any(strcmp(opts.force, 'all'));
    if ~forced && ~strcmp(name, 'pack') && ...
            quadwind.util.step_marker('done', marker, savedMarker, codeHash)
        fprintf('--- %s: done earlier with the same code, skipped\n', name);
        ctx = after_skip(name, ctx);
        log_progress(logDir, mode, name, 'skipped', 0, '');
        continue
    end
    fprintf('--- %s: started\n', name);
    started = tic;
    try
        quadwind.util.step_marker('clear', marker, savedMarker);
        if isfield(flightSteps, name)
            stamp = fullfile(stateDir, ['flights_', name, '.json']);
            folder = fullfile(outRoot, flightSteps.(name));
            saved = '';
            if ~isempty(ckpt)
                saved = fullfile(ckpt, relative(root, folder));
            end
            kept = quadwind.util.keep_flights(folder, stamp, flightHash, forced, saved);
            quadwind.util.checkpoint(relative(root, stamp));
            if kept
                fprintf('going on from the flights this code has already flown\n');
            end
        end
        ctx = run_step(name, ctx);
        elapsed = toc(started);
        if quadwind.util.step_marker('write', marker, savedMarker, codeHash, mode, ctx.failed)
            quadwind.util.checkpoint(relative(root, marker));
        else
            fprintf('an earlier step failed: this step runs again next time\n');
        end
        log_progress(logDir, mode, name, 'done', elapsed, '');
        fprintf('--- %s: done in %.1f s\n', name, elapsed);
    catch err
        elapsed = toc(started);
        log_progress(logDir, mode, name, 'failed', elapsed, err.message);
        fprintf(2, '--- %s: FAILED after %.1f s: %s\n', name, elapsed, err.message);
        for k = 1:numel(err.stack)
            fprintf(2, '    at %s line %d\n', err.stack(k).name, err.stack(k).line);
        end
        if any(strcmp(name, {'design', 'tests'}))
            rethrow(err);
        end
        ctx.failed{end + 1} = name;
    end
end
fprintf('=== run_all(''%s'') finished %s ===\n', mode, ...
    char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss')));
if ~ctx.checkPassed
    error('quadwind:run:check', 'the run check failed, see %s', ...
        fullfile(ctx.outRoot, 'run_check.txt'));
end
end

function ctx = run_step(name, ctx)
C = ctx.C;
switch name
    case 'design'
        T = design_calculations(fullfile(ctx.outRoot, 'design', 'design_table.csv'));
        ctx.payload = headline_payload(T);
        fprintf('headline payload %.1f kg\n', ctx.payload);
        closed_loop_poles(fullfile(ctx.outRoot, 'design', 'closed_loop_poles.csv'), C, ...
            ctx.payload);
        checkpoint_folder(ctx, 'design');
    case 'tests'
        results = run_tests(ctx);
        file = fullfile(ctx.outRoot, 'tests', 'test_results.csv');
        quadwind.util.checkpoint(relative(ctx.root, file));
        if any([results.Failed])
            error('quadwind:run:tests', '%d of %d tests failed (see %s)', ...
                sum([results.Failed]), numel(results), file);
        end
    case 'calm'
        ctx = ensure_payload(ctx);
        e1_calm(ctx.outRoot, C, ctx.payload);
        files = {fullfile(ctx.outRoot, 'calm', 'summary.csv'), ...
            fullfile(ctx.outRoot, 'calm', 'paths.png')};
        quadwind.util.checkpoint(cellfun(@(f) relative(ctx.root, f), files, ...
            'UniformOutput', false));
    case 'gust'
        ctx = ensure_payload(ctx);
        G = C.wind.gust;
        if strcmp(ctx.mode, 'quick')
            amps = [0, G.headline_amplitude_m_per_s];
            seeds = C.wind.seeds.tuning(1:2);
        else
            amps = G.amplitudes_m_per_s(:)';
            seeds = C.wind.seeds.test_first + (0:C.wind.seeds.test_count - 1);
        end
        e2_gust_sweep(ctx.outRoot, C, ctx.payload, amps, seeds);
        checkpoint_folder(ctx, 'gust_sweep');
    case 'stress'
        ctx = ensure_payload(ctx);
        S = C.trajectory.stress;
        if strcmp(ctx.mode, 'quick')
            shares = S.quick_shares(:)';
            seeds = C.wind.seeds.tuning(1);
        else
            shares = S.peak_motor_share_targets(:)';
            seeds = C.wind.seeds.test_first + (0:C.wind.seeds.test_count - 1);
        end
        e3_stress(ctx.outRoot, C, ctx.payload, shares, seeds);
        checkpoint_folder(ctx, 'stress');
    case 'payload'
        X = C.experiments.payload;
        payloads = X.options_kg(:)';
        if strcmp(ctx.mode, 'quick')
            payloads = payloads([1, end]);
        end
        e4_payload(ctx.outRoot, C, payloads, scoring_seeds(ctx));
        checkpoint_folder(ctx, 'payload');
    case 'desat'
        ctx = ensure_payload(ctx);
        e5_desat(ctx.outRoot, C, ctx.payload, scoring_seeds(ctx));
        checkpoint_folder(ctx, 'desat');
    case 'model_error'
        ctx = ensure_payload(ctx);
        e6_model_error(ctx.outRoot, C, ctx.payload, C.experiments.model_error.mass_factors, ...
            scoring_seeds(ctx));
        checkpoint_folder(ctx, 'model_error');
    case 'mass_desat'
        ctx = ensure_payload(ctx);
        factors = C.experiments.model_error.mass_factors;
        e10_mass_desat(ctx.outRoot, C, ctx.payload, factors(factors ~= 1), ...
            scoring_seeds(ctx));
        checkpoint_folder(ctx, 'mass_desat');
    case 'tuning'
        ctx = ensure_payload(ctx);
        X = C.experiments.tuning;
        if strcmp(ctx.mode, 'quick')
            e7_tuning(ctx.outRoot, C, ctx.payload, X.quick_evaluations, ...
                C.wind.seeds.tuning(1), C.wind.seeds.tuning(2));
        else
            e7_tuning(ctx.outRoot, C, ctx.payload, X.evaluations, C.wind.seeds.tuning, ...
                scoring_seeds(ctx));
        end
        checkpoint_folder(ctx, 'tuning');
    case 'gust_timing'
        ctx = ensure_payload(ctx);
        e11_gust_timing(ctx.outRoot, C, ctx.payload, scoring_seeds(ctx));
        checkpoint_folder(ctx, 'gust_timing');
    case 'many_seeds'
        ctx = ensure_payload(ctx);
        X = C.experiments.many_seeds;
        seeds = X.first_seed + (0:X.count - 1);
        if strcmp(ctx.mode, 'quick')
            seeds = C.wind.seeds.tuning(1:2);
        end
        e9_many_seeds(ctx.outRoot, C, ctx.payload, seeds);
        checkpoint_folder(ctx, 'many_seeds');
    case 'compute'
        ctx = ensure_payload(ctx);
        seeds = scoring_seeds(ctx);
        e8_compute(ctx.outRoot, C, ctx.payload, seeds(1));
        checkpoint_folder(ctx, 'compute');
    case 'figures'
        ctx = ensure_payload(ctx);
        make_figures(ctx.outRoot, C, ctx.payload);
        for folder = {'design', 'wind', 'gust_sweep', 'stress', 'payload', 'model_error', ...
                'desat', 'tuning', 'compute'}
            checkpoint_folder(ctx, folder{1});
        end
        seeds = scoring_seeds(ctx);
        make_readme_assets(ctx.outRoot, C, ctx.payload, seeds(1), asset_dir(ctx));
        files = dir(fullfile(asset_dir(ctx), '*.*'));
        files = files(~[files.isdir]);
        quadwind.util.checkpoint(arrayfun(@(f) relative(ctx.root, ...
            fullfile(f.folder, f.name)), files, 'UniformOutput', false));
    case 'pack'
        ctx = pack_results(ctx);
end
end

function seeds = scoring_seeds(ctx)
%SCORING_SEEDS  Test seeds for a full run; one tuning seed for a quick run (no peeking).
W = ctx.C.wind.seeds;
if strcmp(ctx.mode, 'quick')
    seeds = W.tuning(1);
else
    seeds = W.test_first + (0:W.test_count - 1);
end
end

function folder = asset_dir(ctx)
%ASSET_DIR  README pictures: assets/ for a full run, reports/quick/assets/ for a quick one.
if strcmp(ctx.mode, 'quick')
    folder = fullfile(ctx.outRoot, 'assets');
else
    folder = fullfile(ctx.root, 'assets');
end
end

function checkpoint_folder(ctx, name)
%CHECKPOINT_FOLDER  Copy one experiment's summary files to the checkpoint folder.
files = dir(fullfile(ctx.outRoot, name, '*.*'));
files = files(~[files.isdir]);
paths = arrayfun(@(f) relative(ctx.root, fullfile(f.folder, f.name)), files, ...
    'UniformOutput', false);
if ~isempty(paths)
    quadwind.util.checkpoint(paths);
end
end

function ctx = after_skip(name, ctx)
if strcmp(name, 'design')
    ctx = ensure_payload(ctx);
end
end

function ctx = ensure_payload(ctx)
if isnan(ctx.payload)
    T = design_calculations('');
    ctx.payload = headline_payload(T);
end
end

function p = headline_payload(T)
row = strcmp(T.quantity, 'headline payload (rule in DECISIONS D3)');
p = T.value(row);
if iscell(p)
    p = p{1};
end
if isnan(p)
    error('quadwind:run:payload', 'no payload option meets the rule of DECISIONS D3');
end
end

function results = run_tests(ctx)
suite = matlab.unittest.TestSuite.fromFolder(fullfile(ctx.root, 'tests'));
results = run(suite);
T = table(string({results.Name})', [results.Passed]', [results.Failed]', ...
    [results.Incomplete]', [results.Duration]', 'VariableNames', ...
    {'test', 'passed', 'failed', 'incomplete', 'seconds'});
folder = fullfile(ctx.outRoot, 'tests');
if ~isfolder(folder)
    mkdir(folder);
end
writetable(T, fullfile(folder, 'test_results.csv'));
fprintf('tests: %d passed, %d failed, %d incomplete\n', sum(T.passed), sum(T.failed), ...
    sum(T.incomplete));
end

function ctx = pack_results(ctx)
ctx.checkPassed = run_check(ctx);
env = table(string(version('-release')), string(char(datetime('now', 'Format', ...
    'yyyy-MM-dd HH:mm:ss'))), 1, 'VariableNames', {'matlab_release', 'finished', 'threads'});
writetable(env, fullfile(ctx.outRoot, 'environment.csv'));
files = dir(fullfile(ctx.outRoot, '**', '*.*'));
files = files(~[files.isdir]);
keep = endsWith({files.name}, {'.csv', '.png', '.gif', '.txt', '.json'});
files = files(keep);
if strcmp(ctx.mode, 'full')
    assets = dir(fullfile(asset_dir(ctx), '*.*'));
    files = [files; assets(~[assets.isdir])];
end
paths = arrayfun(@(f) relative(ctx.root, fullfile(f.folder, f.name)), files, ...
    'UniformOutput', false);
logs = dir(fullfile(ctx.root, 'reports', 'logs', ['*', ctx.mode, '*']));
paths = [paths; arrayfun(@(f) relative(ctx.root, fullfile(f.folder, f.name)), logs, ...
    'UniformOutput', false)];
if strcmp(ctx.mode, 'full')
    paths = paths(~startsWith(paths, ['reports', filesep, 'quick']) & ...
        ~startsWith(paths, 'reports/quick'));
end
paths = unique(paths);
zipFile = fullfile(ctx.root, ['qwt_', ctx.mode, '_results.zip']);
zip(zipFile, paths, ctx.root);
info = dir(zipFile);
fprintf('packed %d files into %s (%.0f KB)\n', numel(paths), zipFile, info.bytes / 1024);
if ~isempty(ctx.zipFolder)
    if ~isfolder(ctx.zipFolder)
        mkdir(ctx.zipFolder);
    end
    copyfile(zipFile, fullfile(ctx.zipFolder, ['qwt_', ctx.mode, '_results.zip']), 'f');
    fprintf('copied the zip to %s\n', ctx.zipFolder);
end
end

function ok = run_check(ctx)
%RUN_CHECK  Final check of a run, written to run_check.txt next to the results.
out = ctx.outRoot;
checks = cell(0, 2);
checks(end + 1, :) = {isempty(ctx.failed), ['every step finished', missing_text(ctx.failed)]};
need = {'design/design_table.csv', 'design/closed_loop_poles.csv', ...
    'design/thrust_margin.png', 'design/closed_loop_poles.png', 'tests/test_results.csv', ...
    'calm/summary.csv', 'calm/paths.png', 'wind/gust_and_turbulence.png', ...
    'gust_sweep/summary.csv', 'gust_sweep/pairs.csv', 'gust_sweep/metrics_vs_gust.png', ...
    'stress/periods.csv', 'stress/summary.csv', 'stress/pairs.csv', ...
    'stress/gust_effect.csv', 'stress/gust_added_pairs.csv', 'stress/metrics_vs_share.png', ...
    'stress/gust_effect.png', 'payload/summary.csv', 'payload/pairs.csv', ...
    'payload/metrics_vs_payload.png', 'desat/summary.csv', 'desat/pairs.csv', ...
    'desat/against_rule_mpc.csv', 'tuning/against_rule_mpc.csv', ...
    'desat/ablation.png', 'model_error/summary.csv', 'model_error/pairs.csv', ...
    'model_error/mass_error.png', 'tuning/summary.csv', 'tuning/pairs.csv', ...
    'tuning/tuned_vs_rule.png', 'many_seeds/summary.csv', 'compute/compute.csv', ...
    'gust_timing/summary.csv', 'gust_timing/pairs.csv', ...
    'mass_desat/summary.csv', 'mass_desat/against_mpc.csv', 'compute/limiting.csv', ...
    'compute/timing.png'};
present = cellfun(@(f) isfile(fullfile(out, f)), need);
checks(end + 1, :) = {all(present), sprintf('%d expected tables and figures exist%s', ...
    numel(need), missing_text(need(~present)))};
pictures = {'hero.png', 'flight.gif', 'social-preview.png'};
present = cellfun(@(f) isfile(fullfile(asset_dir(ctx), f)), pictures);
checks(end + 1, :) = {all(present), ['README pictures exist', missing_text(pictures(~present))]};
if present(2)
    d = dir(fullfile(asset_dir(ctx), 'flight.gif'));
    checks(end + 1, :) = {d.bytes <= 8e6, sprintf('animation is %.1f MB (limit 8 MB)', ...
        d.bytes / 1e6)};
end
if present(3)
    info = imfinfo(fullfile(asset_dir(ctx), 'social-preview.png'));
    checks(end + 1, :) = {info.Width == 1280 && info.Height == 640, ...
        sprintf('social preview is %d x %d pixels (1280 x 640 wanted)', info.Width, ...
        info.Height)};
end
file = fullfile(out, 'tests', 'test_results.csv');
if isfile(file)
    T = readtable(file);
    checks(end + 1, :) = {~any(T.failed) && ~any(T.incomplete), ...
        sprintf('%d of %d tests passed', sum(T.passed), height(T))};
end
file = fullfile(out, 'calm', 'summary.csv');
if isfile(file)
    T = readtable(file, 'TextType', 'char');
    checks(end + 1, :) = {all(T.sat_share == 0), 'calm air: no motor command reached a limit'};
    gap = abs(T.rmse_m(strcmp(T.controller, 'mpc')) - T.rmse_m(strcmp(T.controller, 'lqr')));
    checks(end + 1, :) = {numel(gap) == 1 && gap < 1e-9, sprintf(['calm air: MPC and LQR ', ...
        'RMSE differ by %.1e m (no bound active, so they must agree)'], gap)};
end
failures = 0;
tables = dir(fullfile(out, '*', 'flights.csv'));
for i = 1:numel(tables)
    T = readtable(fullfile(tables(i).folder, tables(i).name), 'TextType', 'char');
    if ismember('qp_failures', T.Properties.VariableNames)
        failures = failures + sum(T.qp_failures);
    end
end
ok = all([checks{:, 1}]);
lines = cell(size(checks, 1) + 2, 1);
for i = 1:size(checks, 1)
    word = 'PASS';
    if ~checks{i, 1}
        word = 'FAIL';
    end
    lines{i} = sprintf('%s  %s', word, checks{i, 2});
end
lines{end - 1} = sprintf('NOTE  quadprog returned no solution on %d control steps in all', ...
    failures);
if ok
    lines{end} = sprintf('RUN CHECK: PASS (%d checks)', size(checks, 1));
else
    lines{end} = sprintf('RUN CHECK: FAIL (%d of %d checks failed)', ...
        sum(~[checks{:, 1}]), size(checks, 1));
end
fid = fopen(fullfile(out, 'run_check.txt'), 'w');
fprintf(fid, '%s\n', lines{:});
fclose(fid);
fprintf('%s\n', lines{:});
end

function s = missing_text(names)
%MISSING_TEXT  ' (missing or failed: a, b)' for a non-empty list, '' otherwise.
s = '';
if ~isempty(names)
    s = [' (missing or failed: ', strjoin(names, ', '), ')'];
end
end

function log_progress(logDir, mode, step, status, seconds, message)
file = fullfile(logDir, ['progress_', mode, '.csv']);
row = table(string(char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss'))), string(step), ...
    string(status), seconds, string(message), 'VariableNames', ...
    {'time', 'step', 'status', 'seconds', 'message'});
if isfile(file)
    writetable(row, file, 'WriteMode', 'append', 'WriteVariableNames', false);
else
    writetable(row, file);
end
end

function rel = relative(root, file)
rel = file(numel(root) + 2:end);
end

function reset_session(previousThreads)
maxNumCompThreads(previousThreads);
end
