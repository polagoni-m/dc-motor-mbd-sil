function build_models()
%BUILD_MODELS Regenerate MotorCtrl.slx and MotorSys.slx from the .m builders.
root = setup_project();
outDir = fullfile(root, 'build', 'models');
build_motorctrl(outDir);
build_motorsys(outDir);
fprintf('Models built in %s\n', outDir);
end
