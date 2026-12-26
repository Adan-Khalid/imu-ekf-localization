function status = run_all(mode, opts)
%RUN_ALL Run the project end to end: design table, tests, every study, figures.
%   run_all('quick') is a smoke run of a few minutes: short simulated runs,
%   three BROAD trials, 15 min of the TUM VI static recording and the first
%   minute of two TUM VI rooms, the first robot of one UTIAS dataset.
%   Results go to reports/quick/ (not the published numbers) and
%   quick_results.zip.
%
%   run_all('full') runs everything with the sizes of the config files into
%   reports/ and packs full_results.zip.
%
%   Each step is resumable. After a step succeeds, a marker
%   reports/state/<mode>/<step>.txt stores a hash of the code, configs and
%   input files; a later run skips a step whose marker matches. A step whose
%   data is missing returns nothing, is reported as SKIPPED and gets no
%   marker, so it runs again next time. reports/logs keeps the run log and
%   progress_<mode>.csv (one row per step: status, seconds).
%
%   The run ends with an output check, written to
%   reports/logs/run_check_<mode>.txt: every step passed or was done earlier,
%   every test passed, every table and picture the README uses exists, and
%   no step left a skip note. It prints RUN CHECK: PASS or RUN CHECK: FAIL.
%
%   Options (name-value):
%     'force'       cell of step names to run again
%     'stopOnError' stop at the first failed step (default false)
%     'dataRoot'    folder for downloaded data (default tempdir/imuekf_data)
%     'checkpoint'  folder that keeps a copy of the reports after every step,
%                   so a new session continues from there; 'auto' (default)
%                   uses /MATLAB Drive/imuekf_ckpt in MATLAB Online, '' none
%   STATUS is a table with one row per step. Base MATLAB only.
arguments
    mode {mustBeMember(mode, {'quick', 'full'})} = 'quick'
    opts.force cell = {}
    opts.stopOnError (1, 1) logical = false
    opts.dataRoot (1, :) char = ''
    opts.checkpoint (1, :) char = 'auto'
end
root = fileparts(mfilename('fullpath'));
addpath(fullfile(root, 'src'), fullfile(root, 'experiments'), fullfile(root, 'design'));
if strcmp(mode, 'quick')
    outRoot = fullfile(root, 'reports', 'quick');
else
    outRoot = fullfile(root, 'reports');
end
dataRoot = opts.dataRoot;
if isempty(dataRoot)
    dataRoot = fullfile(tempdir, 'imuekf_data');
end
ckpt = opts.checkpoint;
if strcmp(ckpt, 'auto')
    ckpt = '';
    if isfolder('/MATLAB Drive')
        ckpt = fullfile('/MATLAB Drive', 'imuekf_ckpt', mode);
    end
end
stateDir = fullfile(root, 'reports', 'state', mode);
logDir = fullfile(root, 'reports', 'logs');
make_dirs({outRoot, stateDir, logDir, dataRoot});
restore(ckpt, root, mode);
diary(fullfile(logDir, ['run_', mode, '.txt']));
cleanup = onCleanup(@() diary('off'));
stamp = char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss'));
fprintf('run_all(''%s'') started %s\n', mode, stamp);

expFile = @(f) fullfile(root, 'experiments', f);
att = fullfile(outRoot, 'attitude');
allanCsv = fullfile(outRoot, 'allan', 'tumvi_noise.csv');
measured = {allanCsv, fullfile(att, 'broad_noise.csv')};
steps = {
    'design', {}, @() design_calculations([], fullfile(outRoot, 'design', 'design_table.csv'))
    'tests', {fullfile(root, 'tests')}, @() run_tests(root, outRoot, mode)
    'allan', {expFile('e01_allan_tumvi.m')}, @() e01_allan_tumvi(mode, outRoot, dataRoot)
    'broad', {expFile('e02_broad.m')}, @() e02_broad(mode, outRoot, dataRoot)
    'tumvi_rooms', {expFile('e03_tumvi_rooms.m'), allanCsv}, ...
    @() e03_tumvi_rooms(mode, outRoot, dataRoot)
    'robot_demo', [{expFile('e04_robot_demo.m')}, measured], @() e04_robot_demo(mode, outRoot)
    'consistency', [{expFile('e05_consistency.m')}, measured], @() e05_consistency(mode, outRoot)
    'attitude_nees', [{expFile('e06_attitude_nees.m'), fullfile(att, 'broad_trials.csv')}, ...
                      measured], @() e06_attitude_nees(mode, outRoot)
    'utias', {expFile('e07_utias.m')}, @() e07_utias(mode, outRoot, dataRoot)
    'media', {expFile('e08_media.m'), fullfile(outRoot, 'robot', 'utias_test.csv'), ...
              fullfile(outRoot, 'media', 'utias_art.png')}, @() e08_media(outRoot)
    };
common = fullfile(root, {'src', 'config', 'design'});
n = size(steps, 1);
stepStatus = cell(n, 1);
seconds = zeros(n, 1);
message = repmat({''}, n, 1);
for i = 1:n
    name = steps{i, 1};
    h = file_hash([common, steps{i, 2}], mode);
    marker = fullfile(stateDir, [name, '.txt']);
    if ~ismember(name, opts.force) && isfile(marker) && strcmp(strtrim(fileread(marker)), h)
        stepStatus{i} = 'done earlier';
        fprintf('[%s] skipped, unchanged since its last run\n', name);
        continue
    end
    fprintf('[%s] running\n', name);
    t0 = tic;
    try
        result = steps{i, 3}();
        if isempty(result)
            stepStatus{i} = 'SKIPPED (no data)';
            message{i} = 'see the *_skipped.csv note in the reports folder';
        else
            stepStatus{i} = 'PASS';
            write_text(marker, h);
        end
    catch err
        stepStatus{i} = 'FAIL';
        message{i} = err.message;
        fprintf(2, '[%s] FAILED: %s\n', name, getReport(err, 'extended', 'hyperlinks', 'off'));
    end
    seconds(i) = toc(t0);
    fprintf('[%s] %s in %.1f s\n', name, stepStatus{i}, seconds(i));
    log_progress(logDir, mode, name, stepStatus{i}, seconds(i), message{i});
    save_checkpoint(ckpt, root, mode);
    if opts.stopOnError && strcmp(stepStatus{i}, 'FAIL')
        break
    end
end
status = table(steps(:, 1), stepStatus, seconds, message, ...
               'VariableNames', {'step', 'status', 'seconds', 'message'});
fprintf('%s', formattedDisplayText(status, 'SuppressMarkup', true));
fuse.util.write_csv(status, fullfile(logDir, ['status_', mode, '.csv']));
run_check(outRoot, logDir, mode, stepStatus);
zipFile = fullfile(root, [mode, '_results.zip']);
if strcmp(mode, 'quick')
    zip(zipFile, {fullfile('reports', 'quick'), fullfile('reports', 'logs')}, root);
else
    zip(zipFile, {'reports'}, root);
end
if ~isempty(ckpt)
    copyfile(zipFile, ckpt);
end
if any(strcmp(stepStatus, 'FAIL'))
    failed = strjoin(steps(strcmp(stepStatus, 'FAIL'), 1)', ', ');
    fprintf('run_all(''%s''): FAIL in %s\n', mode, failed);
else
    fprintf('run_all(''%s''): PASS\n', mode);
end
end

function T = run_tests(root, outRoot, mode)
%RUN_TESTS Run the unit tests (Slow ones only in the full run).
suite = matlab.unittest.TestSuite.fromFolder(fullfile(root, 'tests'));
if strcmp(mode, 'quick')
    suite = suite.selectIf(~matlab.unittest.selectors.HasTag('Slow'));
end
runner = matlab.unittest.TestRunner.withTextOutput;
results = runner.run(suite);
T = table({results.Name}', [results.Passed]', [results.Failed]', [results.Incomplete]', ...
          [results.Duration]', ...
          'VariableNames', {'test', 'passed', 'failed', 'incomplete', 'seconds'});
fuse.util.write_csv(T, fullfile(outRoot, 'tests', 'test_results.csv'));
if any([results.Failed])
    error('run_all:tests', '%d of %d tests failed.', sum([results.Failed]), numel(results));
end
end

function h = file_hash(items, mode)
%FILE_HASH Checksum of the mode and the bytes of every file under ITEMS.
%   ITEMS are absolute paths of files or folders. A missing path adds its
%   name only, so a data file that appears later changes the hash. Base
%   MATLAB only (MATLAB Online can run without Java): position-weighted
%   sums modulo three primes, enough to tell that an input changed, not a
%   cryptographic hash.
s = feed([0, 0, 0], double(mode));
for i = 1:numel(items)
    p = items{i};
    s = feed(s, double(p));
    if isfile(p)
        files = dir(p);
    elseif isfolder(p)
        files = dir(fullfile(p, '**', '*.*'));
        files = files(~[files.isdir]);
    else
        continue
    end
    [~, order] = sort(fullfile({files.folder}, {files.name}));
    files = files(order);
    for f = files'
        fid = fopen(fullfile(f.folder, f.name), 'r');
        bytes = fread(fid, Inf, '*uint8');
        fclose(fid);
        s = feed(s, double(f.name));
        s = feed(s, double(bytes));
    end
end
h = sprintf('%010d', s);
end

function s = feed(s, x)
%FEED Mix the values X into the three running sums S (each below 2^31).
%   Blocks of 65536 values keep every product exact in double precision.
p = [2147483647, 2147483629, 2147483587];
x = x(:);
for k = 1:65536:numel(x)
    c = x(k:min(k + 65535, numel(x)));
    m = (1:numel(c))';
    v = [sum(c), sum(c .* m), sum(c .* mod(m .* m, 65521))];
    s = mod(mod(s * 1000003, p) + mod(v, p), p);
end
s = mod(mod(s * 1000003, p) + numel(x), p);
end

function run_check(outRoot, logDir, mode, stepStatus)
%RUN_CHECK Check the outputs of a run and write run_check_<mode>.txt.
need = {'allan/sim_recovery.csv', 'allan/sim_recovery_summary.csv', 'allan/tumvi_noise.csv', ...
        'allan/tumvi_reference.csv', ...
        'attitude/broad_reproduction.csv', 'attitude/broad_summary.csv', ...
        'attitude/broad_paired.csv', 'attitude/tumvi_summary.csv', 'attitude/sim_nees.csv', ...
        'robot/demo_summary.csv', 'robot/consistency_cases.csv', 'robot/utias_tuning.csv', ...
        'robot/utias_test.csv', 'robot/utias_summary.csv', 'tests/test_results.csv', ...
        'figures/f01_allan_tumvi.png', ...
        'figures/f03_broad_trial.png', 'figures/f04_broad_rmse.png', ...
        'figures/f05_tumvi_room.png', 'figures/f06_hero_path.png', ...
        'figures/f07_error_bound.png', 'figures/f08_nees_cases.png', ...
        'figures/f09_nees_grid.png', 'figures/f10_broad_nees.png', ...
        'figures/f11_utias_path.png', 'media/tumvi_attitude.gif', 'media/social_preview.png'};
problems = {};
bad = ~ismember(stepStatus, {'PASS', 'done earlier'});
if any(bad)
    problems{end + 1} = ['steps not passed: ', strjoin(stepStatus(bad)', ', ')];
end
missing = need(~cellfun(@(f) isfile(fullfile(outRoot, f)), need));
if ~isempty(missing)
    problems{end + 1} = ['missing: ', strjoin(missing, ', ')];
end
tests = fullfile(outRoot, 'tests', 'test_results.csv');
if isfile(tests)
    T = readtable(tests);
    if any(T.failed > 0) || any(T.incomplete > 0)
        problems{end + 1} = 'a test failed or did not finish';
    end
end
notes = dir(fullfile(outRoot, '**', '*_skipped.csv'));
if ~isempty(notes)
    problems{end + 1} = ['skip notes: ', strjoin({notes.name}, ', ')];
end
verdict = 'RUN CHECK: PASS';
if ~isempty(problems)
    verdict = ['RUN CHECK: FAIL (', strjoin(problems, '; '), ')'];
end
write_text(fullfile(logDir, ['run_check_', mode, '.txt']), verdict);
fprintf('%s\n', verdict);
end

function make_dirs(list)
%MAKE_DIRS Create folders that do not exist.
for i = 1:numel(list)
    if ~isfolder(list{i})
        mkdir(list{i});
    end
end
end

function write_text(file, txt)
%WRITE_TEXT Write one line of text.
fid = fopen(file, 'w');
fprintf(fid, '%s\n', txt);
fclose(fid);
end

function log_progress(logDir, mode, name, st, sec, msg)
%LOG_PROGRESS Append one row to progress_<mode>.csv.
file = fullfile(logDir, ['progress_', mode, '.csv']);
isNew = ~isfile(file);
fid = fopen(file, 'a');
if isNew
    fprintf(fid, 'time,step,status,seconds,message\n');
end
msg = strrep(strrep(msg, '"', ''''), newline, ' ');
fprintf(fid, '%s,%s,%s,%.1f,"%s"\n', char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss')), ...
        name, st, sec, msg);
fclose(fid);
end

function save_checkpoint(ckpt, root, mode)
%SAVE_CHECKPOINT Copy the reports and step markers to the checkpoint folder.
if isempty(ckpt)
    return
end
if ~isfolder(ckpt)
    mkdir(ckpt);
end
if strcmp(mode, 'quick')
    src = fullfile(root, 'reports', 'quick');
else
    src = fullfile(root, 'reports');
end
copyfile(src, fullfile(ckpt, 'reports'));
copyfile(fullfile(root, 'reports', 'state', mode), fullfile(ckpt, 'state'));
end

function restore(ckpt, root, mode)
%RESTORE Bring back the reports and markers of an interrupted run.
if isempty(ckpt) || ~isfolder(fullfile(ckpt, 'state'))
    return
end
local = fullfile(root, 'reports', 'state', mode);
if ~isempty(dir(fullfile(local, '*.txt')))
    return
end
if strcmp(mode, 'quick')
    dst = fullfile(root, 'reports', 'quick');
else
    dst = fullfile(root, 'reports');
end
copyfile(fullfile(ckpt, 'reports'), dst);
copyfile(fullfile(ckpt, 'state'), local);
fprintf('Restored finished steps from %s\n', ckpt);
end
