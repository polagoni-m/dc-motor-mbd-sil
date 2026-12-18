function root = setup_project()
%SETUP_PROJECT Add project folders to the path and route all generated
%   artefacts (models, slprj cache, code) into build/ (git-ignored).
root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root, 'params'), fullfile(root, 'model_build'), ...
        fullfile(root, 'scenarios'), fullfile(root, 'scripts'), fullfile(root, 'tests'));
buildDir = fullfile(root, 'build');
dirs = {buildDir, fullfile(buildDir, 'models'), fullfile(buildDir, 'cache'), ...
        fullfile(buildDir, 'codegen'), fullfile(buildDir, 'b2b'), fullfile(buildDir, 'metrics')};
for k = 1:numel(dirs)
    if ~isfolder(dirs{k}), mkdir(dirs{k}); end
end
addpath(fullfile(buildDir, 'models'));
Simulink.fileGenControl('set', 'CacheFolder', fullfile(buildDir, 'cache'), ...
    'CodeGenFolder', fullfile(buildDir, 'codegen'), 'createDir', true);
evalin('base', 'plant_params; ctrl_params;');
% tools such as Model Advisor, Coverage and Design Verifier write report
% folders into the current folder: keep them inside build/
cd(buildDir);
end
