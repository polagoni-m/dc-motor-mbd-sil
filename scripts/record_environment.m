function env = record_environment()
%RECORD_ENVIRONMENT Write results/environment_matlab.json: MATLAB release,
%   relevant installed products (ver), license('test') availability flags and
%   the selected MATLAB C compiler (name and version).
%   No licence numbers, machine identifiers or local paths are recorded.
root = setup_project();
v = ver;
want = {'MATLAB','Simulink','Stateflow','Embedded Coder','MATLAB Coder','Simulink Coder', ...
        'Simulink Test','Simulink Check','Simulink Coverage','Simulink Design Verifier', ...
        'Polyspace Bug Finder','Polyspace Code Prover'};
installed = struct('product', {}, 'version', {});
for k = 1:numel(want)
    i = find(strcmp({v.Name}, want{k}), 1);
    if ~isempty(i)
        installed(end+1) = struct('product', v(i).Name, 'version', v(i).Version); %#ok<AGROW>
    end
end
feats = {'Simulink','Stateflow','RTW_Embedded_Coder','MATLAB_Coder','Real-Time_Workshop', ...
         'Simulink_Test','SL_Verification_Validation','Simulink_Coverage', ...
         'Simulink_Design_Verifier','PolySpace_Bug_Finder','PolySpace_Server_C_CPP'};
lic = struct();
for k = 1:numel(feats)
    lic.(strrep(feats{k}, '-', '_')) = logical(license('test', feats{k}));
end
cc = mex.getCompilerConfigurations('C', 'Installed');
sel = mex.getCompilerConfigurations('C', 'Selected');
env = struct();
env.matlab_release = version('-release');
env.matlab_version = version;
env.installed_products = installed;
env.license_test = lic;
env.not_installed = setdiff(want, {installed.product});
env.matlab_c_compilers_installed = numel(cc);
% compiler name and version only (no installation path)
if isempty(sel)
    env.matlab_c_compiler_selected = struct('name', '', 'version', '');
else
    env.matlab_c_compiler_selected = struct('name', sel.Name, 'version', sel.Version);
end
env.note = ['The selected C compiler is used by Simulink software-in-the-loop (SIL) ', ...
            'simulation mode (scripts/run_sil_mode_b2b.m). The generated ERT code is ', ...
            'also compiled with gcc on Linux/WSL2 and replayed by a C harness (sil/).'];
f = fullfile(root, 'results', 'environment_matlab.json');
fid = fopen(f, 'w'); fwrite(fid, jsonencode(env, 'PrettyPrint', true)); fclose(fid);
disp(jsonencode(env));
end
