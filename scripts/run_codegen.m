function info = run_codegen()
%RUN_CODEGEN Generate ERT C code for MotorCtrl with Embedded Coder (code only).
%   The compiled SIL executable is built outside MATLAB by sil/run_sil.sh.
root = setup_project();
load_system('MotorCtrl');
slbuild('MotorCtrl');
codeDir = fullfile(root, 'build', 'codegen', 'MotorCtrl_ert_rtw');
files = [dir(fullfile(codeDir, '*.c')); dir(fullfile(codeDir, '*.h'))];

info = struct();
info.model = 'MotorCtrl';
info.tool = 'Embedded Coder';
params = {'SystemTargetFile','TargetLang','Solver','FixedStep','EnableMultiTasking', ...
          'ProdHWDeviceType','CodeInterfacePackaging','DefaultParameterBehavior', ...
          'SupportNonFinite','SupportContinuousTime','MatFileLogging','GenCodeOnly'};
for k = 1:numel(params)
    info.config.(params{k}) = get_param('MotorCtrl', params{k});
end
info.compiled_step_size_s = evalin('base', 'Ts');
info.entry_points = {'MotorCtrl_initialize', 'MotorCtrl_step'};  % terminate omitted (IncludeMdlTerminateFcn = off)
info.files = sort({files.name});
f = fullfile(root, 'results', 'codegen.json');
fid = fopen(f, 'w'); fwrite(fid, jsonencode(info, 'PrettyPrint', true)); fclose(fid);
fprintf('Generated %d files in build/codegen/MotorCtrl_ert_rtw\n', numel(files));
end
