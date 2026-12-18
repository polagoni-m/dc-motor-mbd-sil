function cov = run_coverage()
%RUN_COVERAGE Simulink Coverage of MotorCtrl over all MIL scenario input vectors.
%   Runs the standalone controller (normal mode) with decision, condition and
%   MC/DC coverage enabled and aggregates across scenarios.
root = setup_project();
b2bDir = fullfile(root, 'build', 'b2b');
load_system('MotorCtrl');
names = fieldnames(scenario_catalog());
total = [];
for s = 1:numel(names)
    S = load(fullfile(b2bDir, [names{s} '_cl.mat']));
    [ds, t] = ctrl_input_dataset(S.r);
    in = Simulink.SimulationInput('MotorCtrl');
    in = in.setExternalInput(ds);
    in = in.setModelParameter('StopTime', sprintf('%.6f', t(end)), ...
        'CovEnable', 'on', 'CovMetricStructuralLevel', 'MCDC', ...
        'CovSaveSingleToWorkspaceVar', 'on', 'CovSaveName', 'covdata', ...
        'CovHighlightResults', 'off', 'CovHtmlReporting', 'off');
    out = sim(in);
    if isempty(total), total = out.covdata; else, total = total + out.covdata; end
end

targets = {'MotorCtrl', 'MotorCtrl/Supervisor'};
labels = {'model', 'supervisor_chart'};
cov = struct();
cov.tool = 'Simulink Coverage';
cov.level = 'MIL, standalone MotorCtrl, all scenario input vectors aggregated';
cov.scenarios = names';
for k = 1:numel(targets)
    c = struct();
    c.decision = pack(decisioninfo(total, targets{k}));
    c.condition = pack(conditioninfo(total, targets{k}));
    c.mcdc = pack(mcdcinfo(total, targets{k}));
    cov.(labels{k}) = c;
end
f = fullfile(root, 'results', 'coverage.json');
fid = fopen(f, 'w'); fwrite(fid, jsonencode(cov, 'PrettyPrint', true)); fclose(fid);
disp(jsonencode(cov));
end

function s = pack(v)
if isempty(v)
    s = struct('covered', 0, 'total', 0, 'percent', []);
else
    s = struct('covered', v(1), 'total', v(2), 'percent', round(100 * v(1) / v(2), 1));
end
end
