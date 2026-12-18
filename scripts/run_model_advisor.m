function ma = run_model_advisor()
%RUN_MODEL_ADVISOR Run Model Advisor (Simulink Check) on MotorCtrl.
%   Check set: all High-Integrity System Modeling checks (mathworks.hism.*)
%   plus "Check model configuration settings against code generation
%   objectives" (mathworks.codegen.CodeGenSanity). Records per-check status.
root = setup_project();
load_system('MotorCtrl');
adv = Simulink.ModelAdvisor.getModelAdvisor('MotorCtrl', 'new');
ids = cellfun(@(c) c.ID, adv.CheckCellArray, 'UniformOutput', false);
sel = ids(startsWith(ids, 'mathworks.hism.') | strcmp(ids, 'mathworks.codegen.CodeGenSanity'));
res = ModelAdvisor.run({'MotorCtrl'}, sel, 'DisplayResults', 'None');
r = res{1};
checks = struct('id', {}, 'name', {}, 'status', {});
objs = r.CheckResultObjs;
for k = 1:numel(objs)
    checks(end+1) = struct('id', objs(k).checkID, 'name', objs(k).checkName, ...
                           'status', char(string(objs(k).status))); %#ok<AGROW>
end
ma = struct();
ma.tool = 'Model Advisor (Simulink Check)';
ma.model = 'MotorCtrl';
ma.check_set = 'mathworks.hism.* (high-integrity modeling) + mathworks.codegen.CodeGenSanity';
ma.num_checks = numel(sel);
ma.num_pass = r.numPass;
ma.num_warn = r.numWarn;
ma.num_fail = r.numFail;
ma.num_not_run = r.numNotRun;
ma.checks = checks;
f = fullfile(root, 'results', 'model_advisor.json');
fid = fopen(f, 'w'); fwrite(fid, jsonencode(ma, 'PrettyPrint', true)); fclose(fid);
fprintf('Model Advisor: %d checks, pass %d, warn %d, fail %d, not run %d\n', ...
    ma.num_checks, ma.num_pass, ma.num_warn, ma.num_fail, ma.num_not_run);
end
