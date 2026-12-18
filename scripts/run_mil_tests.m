function results = run_mil_tests()
%RUN_MIL_TESTS Run the closed-loop MIL suite and write results/mil_results.json.
import matlab.unittest.TestSuite
import matlab.unittest.TestRunner

root = setup_project();
mdir = fullfile(root, 'build', 'metrics');
delete(fullfile(mdir, '*.json'));

suite = TestSuite.fromClass(?MotorCtrlMILTest);
runner = TestRunner.withTextOutput;
res = runner.run(suite);

tests = struct('name', {}, 'requirements', {}, 'passed', {}, 'metrics', {});
for k = 1:numel(res)
    nm = extractAfter(res(k).Name, '/');
    mf = fullfile(mdir, [nm '.json']);
    if isfile(mf)
        s = jsondecode(fileread(mf));
        metrics = s.metrics;
    else
        metrics = struct([]);
    end
    tags = suite(k).Tags;
    tests(end+1) = struct('name', nm, 'requirements', {cellstr(tags(:))'}, ...
        'passed', res(k).Passed, 'metrics', metrics); %#ok<AGROW>
end

results = struct();
results.suite = 'MotorCtrlMILTest';
results.framework = 'Simulink Test sltest.TestCase (MATLAB-based Simulink tests)';
results.level = ['MIL: closed loop (MotorSys plant + referenced MotorCtrl, normal mode) for all ', ...
    'scenarios; voltageLimitsOpenLoopOverhauling drives the standalone MotorCtrl open loop'];
results.scenarios = fieldnames(scenario_catalog())';
results.total = numel(res);
results.passed = sum([res.Passed]);
results.failed = sum([res.Failed]);
results.tests = tests;

f = fullfile(root, 'results', 'mil_results.json');
fid = fopen(f, 'w'); fwrite(fid, jsonencode(results, 'PrettyPrint', true)); fclose(fid);
fprintf('MIL: %d/%d passed -> %s\n', results.passed, results.total, f);
end
