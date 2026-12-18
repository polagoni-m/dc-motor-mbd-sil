function res = run_sil_mode_b2b(varargin)
%RUN_SIL_MODE_B2B Back-to-back MIL vs Simulink SIL simulation mode for MotorCtrl.
%   For each of the 8 closed-loop scenarios, the controller inputs logged
%   during closed-loop MIL are fed to the standalone MotorCtrl model twice:
%     1. SimulationMode 'normal'                      (MIL)
%     2. SimulationMode 'software-in-the-loop (sil)'  (top-model SIL)
%   In SIL mode Simulink generates ERT code for MotorCtrl, compiles it with
%   the MATLAB-selected C compiler into a host executable, and exchanges
%   inputs/outputs with it every step. Outputs are compared sample by sample
%   and written to results/sil_mode_b2b.json.
%
%   Prerequisites: scripts/run_mil_tests.m and run_b2b_mil.m have produced
%   build/b2b/<scenario>_cl.mat and <scenario>_mil_out.csv, and a supported
%   C compiler is selected in MATLAB (mex -setup C). For MinGW-w64, set the
%   MW_MINGW64_LOC environment variable to the MinGW-w64 installation folder
%   before starting MATLAB (or with setenv inside MATLAB).
%
%   run_sil_mode_b2b('profile', true) additionally runs every scenario once
%   more with code execution profiling and records host-PC execution times.
p = inputParser;
p.addParameter('profile', true);
p.parse(varargin{:});

root = setup_project();
b2bDir = fullfile(root, 'build', 'b2b');

cc = mex.getCompilerConfigurations('C', 'Selected');
if isempty(cc)
    error('run_sil_mode_b2b:noCompiler', ...
        'No C compiler selected: set MW_MINGW64_LOC and run "mex -setup C".');
end

% SIL builds go to their own folders so the ERT code in build/codegen (used
% by the gcc replay in sil/run_sil.sh) is not overwritten.
silGen = fullfile(root, 'build', 'codegen_sil');
silCache = fullfile(root, 'build', 'cache_sil');
if ~isfolder(silGen), mkdir(silGen); end
if ~isfolder(silCache), mkdir(silCache); end
oldCfg = Simulink.fileGenControl('getConfig');
Simulink.fileGenControl('set', 'CodeGenFolder', silGen, 'CacheFolder', silCache, 'createDir', true);
cleanup = onCleanup(@() restoreFileGen(oldCfg));

mdl = 'MotorCtrl';
load_system(mdl);
% SIL configuration (not saved to the .slx): the generated code must run on
% the host, so on Windows the production hardware is Windows x86-64; the
% committed ERT build (run_codegen.m) keeps Linux x86-64 for the gcc replay.
% Both are 64-bit Intel with 8/16/32-bit char/short/int and IEEE-754 single
% float; they differ only in the width of 'long' (32 vs 64 bits), which the
% MotorCtrl code does not use.
if ispc, hostHw = 'Intel->x86-64 (Windows64)'; else, hostHw = 'Intel->x86-64 (Linux 64)'; end
set_param(mdl, 'ProdHWDeviceType', hostHw, ...
    'GenCodeOnly', 'off', 'CodeExecutionProfiling', 'off', 'GenerateReport', 'off');
silCfg = struct();
cfgNames = {'SystemTargetFile', 'ProdHWDeviceType', 'Toolchain', 'BuildConfiguration', ...
            'CodeInterfacePackaging', 'DefaultParameterBehavior', 'SupportNonFinite'};
for k = 1:numel(cfgNames)
    silCfg.(cfgNames{k}) = get_param(mdl, cfgNames{k});
end

names = fieldnames(scenario_catalog());
outNames = {'v_cmd', 'mode', 'fault_code', 'vel_est'};
TOL = struct('v_cmd', 1e-4, 'vel_est', 1e-4);   % same as tools/b2b_compare.py
per = struct();
for s = 1:numel(names)
    sc = names{s};
    S = load(fullfile(b2bDir, [sc '_cl.mat']));
    [ds, t] = ctrl_input_dataset(S.r);
    stopT = sprintf('%.6f', t(end));
    in = Simulink.SimulationInput(mdl);
    in = in.setExternalInput(ds);
    in = in.setModelParameter('StopTime', stopT);
    yMil = simOutputs(in.setModelParameter('SimulationMode', 'normal'), outNames);
    ySil = simOutputs(in.setModelParameter('SimulationMode', 'software-in-the-loop (sil)'), outNames);
    N = numel(t);
    assert(size(yMil, 1) == N && size(ySil, 1) == N, 'sample count mismatch in %s', sc);
    % k, v_cmd, mode, fault_code, vel_est; values were written from single with 9
    % significant digits, so rounding back to single recovers them exactly
    ref = double(single(readmatrix(fullfile(b2bDir, [sc '_mil_out.csv']))));
    assert(size(ref, 1) == N, 'MIL reference length mismatch in %s', sc);

    r = struct('samples', N);
    for k = [1 4]
        e = abs(ySil(:, k) - yMil(:, k));
        r.(['max_abs_err_' outNames{k}]) = max(e);
        r.(['bit_exact_samples_' outNames{k}]) = sum(e == 0);
    end
    for k = [2 3]
        r.(['mismatches_' outNames{k}]) = sum(ySil(:, k) ~= yMil(:, k));
    end
    r.pass = r.max_abs_err_v_cmd <= TOL.v_cmd && r.max_abs_err_vel_est <= TOL.vel_est && ...
             r.mismatches_mode == 0 && r.mismatches_fault_code == 0;
    % this run's normal-mode outputs vs the MIL reference used by the gcc replay
    r.mil_vs_gcc_replay_reference_max_abs_diff = max(abs(yMil - ref(:, 2:5)), [], 'all');
    per.(sc) = r;
    fprintf('%-14s N=%5d  SIL-MIL max|err| v_cmd=%g vel_est=%g  mode/fault mismatches=%d/%d\n', ...
        sc, N, r.max_abs_err_v_cmd, r.max_abs_err_vel_est, r.mismatches_mode, r.mismatches_fault_code);
end

pv = struct2cell(per); pv = [pv{:}];
overall = struct();
overall.scenarios = numel(pv);
overall.total_samples = sum([pv.samples]);
overall.max_abs_err_v_cmd = max([pv.max_abs_err_v_cmd]);
overall.max_abs_err_vel_est = max([pv.max_abs_err_vel_est]);
overall.mismatches_mode = sum([pv.mismatches_mode]);
overall.mismatches_fault_code = sum([pv.mismatches_fault_code]);
overall.bit_exact_samples_v_cmd = sum([pv.bit_exact_samples_v_cmd]);
overall.bit_exact_samples_vel_est = sum([pv.bit_exact_samples_vel_est]);
overall.bit_exact = overall.bit_exact_samples_v_cmd == overall.total_samples && ...
    overall.bit_exact_samples_vel_est == overall.total_samples && ...
    overall.mismatches_mode == 0 && overall.mismatches_fault_code == 0;
overall.pass = all([pv.pass]);

res = struct();
res.comparison = ['MIL (MotorCtrl, normal mode) vs SIL (MotorCtrl top model in Simulink ', ...
    'software-in-the-loop simulation mode; generated code compiled and run on the Windows host PC)'];
res.inputs = ['controller inputs logged at 1 kHz during the 8 closed-loop MIL scenarios ', ...
    '(build/b2b/<scenario>_cl.mat), the same vectors as the gcc replay in sil/run_sil.sh'];
res.compiler = struct('name', cc.Name, 'version', cc.Version, 'manufacturer', cc.Manufacturer, ...
    'source', 'mex.getCompilerConfigurations(''C'',''Selected'')');
res.matlab_version = version;
[tcName, cflags] = silBuildFlags(fullfile(silGen, 'MotorCtrl_ert_rtw', 'MotorCtrl.mk'));
silCfg.toolchain_resolved = tcName;
silCfg.model_code_cflags = cflags;
res.sil_config = silCfg;
res.generated_code_vs_ert_build = compareCode(fullfile(root, 'build', 'codegen', 'MotorCtrl_ert_rtw'), ...
    fullfile(silGen, 'MotorCtrl_ert_rtw'));
res.tolerance_abs = TOL;
res.exact_match = {'mode', 'fault_code'};
res.overall = overall;
res.per_scenario = per;

if p.Results.profile
    res.host_execution_profile = profileRuns(mdl, names, b2bDir);
end

f = fullfile(root, 'results', 'sil_mode_b2b.json');
fid = fopen(f, 'w'); fwrite(fid, jsonencode(res, 'PrettyPrint', true)); fclose(fid);
disp(jsonencode(overall));
close_system(mdl, 0);
end

% ---- local helpers ------------------------------------------------------
function Y = simOutputs(in, outNames)
out = sim(in);
Y = [];
for k = 1:numel(outNames)
    y = double(squeeze(out.yout.getElement(k).Values.Data));   % root outport order
    Y(:, k) = y(:); %#ok<AGROW>
end
end

function prof = profileRuns(mdl, names, b2bDir)
% One more SIL run per scenario with code execution profiling. The numbers
% are execution times of the SIL executable on the Windows host PC; they say
% nothing about timing on an embedded processor.
set_param(mdl, 'CodeExecutionProfiling', 'on', 'CodeProfilingSaveOptions', 'AllData', ...
    'CodeExecutionProfileVariable', 'executionProfile');
ticksStep = [];
ticksInit = [];
for s = 1:numel(names)
    S = load(fullfile(b2bDir, [names{s} '_cl.mat']));
    [ds, t] = ctrl_input_dataset(S.r);
    in = Simulink.SimulationInput(mdl);
    in = in.setExternalInput(ds);
    in = in.setModelParameter('StopTime', sprintf('%.6f', t(end)), ...
        'SimulationMode', 'software-in-the-loop (sil)');
    out = sim(in);
    ep = out.executionProfile;
    tps = double(ep.TimerTicksPerSecond);
    for i = 1:numel(ep.Sections)
        sec = ep.Sections(i);
        tk = double(sec.ExecutionTimeInTicks(:));
        if contains(sec.Name, 'initialize')
            ticksInit = [ticksInit; tk]; %#ok<AGROW>
        elseif contains(sec.Name, 'step')
            ticksStep = [ticksStep; tk]; %#ok<AGROW>
        end
    end
end
set_param(mdl, 'CodeExecutionProfiling', 'off');
ns = @(x) x / tps * 1e9;
prof = struct();
prof.note = ['Execution times of the generated code inside the SIL executable on the ', ...
    'Windows host PC (x86-64, non-real-time OS, instrumented build). Host-PC numbers ', ...
    'only; they are not target-processor timing.'];
prof.timer_ticks_per_second = tps;
prof.timer_resolution_ns = 1e9 / tps;
prof.step_calls = numel(ticksStep);
prof.step_ns = struct('mean', ns(mean(ticksStep)), 'median', ns(median(ticksStep)), ...
    'p99', ns(prctile(ticksStep, 99)), 'max', ns(max(ticksStep)));
prof.initialize_calls = numel(ticksInit);
if ~isempty(ticksInit)
    prof.initialize_ns_max = ns(max(ticksInit));
end
end

function [tcName, flags] = silBuildFlags(mk)
% Toolchain name and compiler flags used for the model code, read from the
% generated makefile (flags only; no paths).
txt = fileread(mk);
tok = regexp(txt, '# Toolchain Name:\s*([^\r\n]+)', 'tokens', 'once');
tcName = strtrim(tok{1});
blocks = [regexp(txt, '^C_STANDARD_OPTS\s*=([^\r\n]*)', 'tokens', 'once', 'lineanchors'), ...
          regexp(txt, '^CFLAGS\s*=((?:[^\r\n]*\\\r?\n)*[^\r\n]*)', 'tokens', 'once', 'lineanchors'), ...
          regexp(txt, '^CFLAGS_TFL\s*=([^\r\n]*)', 'tokens', 'once', 'lineanchors')];
words = regexp(strjoin(blocks, ' '), '\S+', 'match');
words = words(startsWith(words, '-') & ~strcmp(words, '-c'));
flags = strjoin(words, ' ');
end

function r = compareCode(ertDir, silDir)
% Compare the SIL build's generated sources with the committed-config ERT
% build (Linux x86-64), ignoring the header comment lines that carry the
% generation time stamp and the hardware selection.
r = struct('identical_except_header_comments', {{}}, 'different', {{}});
if ~isfolder(ertDir)
    r.note = 'ERT build (scripts/run_codegen.m) not found';
    return
end
files = {'MotorCtrl.c', 'MotorCtrl.h', 'MotorCtrl_private.h', 'MotorCtrl_types.h', 'rtwtypes.h'};
for k = 1:numel(files)
    a = stripHeader(fileread(fullfile(ertDir, files{k})));
    b = stripHeader(fileread(fullfile(silDir, files{k})));
    if isequal(a, b)
        r.identical_except_header_comments{end+1} = files{k};
    else
        r.different{end+1} = files{k};
    end
end
if isequal(r.different, {'rtwtypes.h'})
    r.note = ['rtwtypes.h differs because the Windows64 hardware setting has a 32-bit long, so ', ...
        'Embedded Coder omits the int64_T/uint64_T typedefs (not used by MotorCtrl).'];
end
end

function s = stripHeader(s)
lines = splitlines(s);
drop = contains(lines, 'C/C++ source code generated on') | contains(lines, 'Embedded hardware selection');
s = strjoin(lines(~drop), newline);
end

function restoreFileGen(cfg)
Simulink.fileGenControl('setConfig', 'config', cfg);
end
