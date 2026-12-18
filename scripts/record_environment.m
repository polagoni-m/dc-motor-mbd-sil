function env = record_environment()
%RECORD_ENVIRONMENT Write results/environment_matlab.json: MATLAB release,
%   relevant installed products (ver) and license('test') availability flags.
%   No licence numbers or machine identifiers are recorded.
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
env = struct();
env.matlab_release = version('-release');
env.matlab_version = version;
env.installed_products = installed;
env.license_test = lic;
env.not_installed = setdiff(want, {installed.product});
env.matlab_c_compilers_installed = numel(cc);
env.note = ['No MATLAB-supported C compiler was installed on the Windows host, so Simulink ', ...
            'SIL simulation mode could not be used; generated code is compiled with gcc ', ...
            'and replayed by a C harness instead (see sil/).'];
f = fullfile(root, 'results', 'environment_matlab.json');
fid = fopen(f, 'w'); fwrite(fid, jsonencode(env, 'PrettyPrint', true)); fclose(fid);
disp(jsonencode(env));
end
