function build_motorctrl(outDir)
%BUILD_MOTORCTRL Build the MotorCtrl controller model from scratch.
%   Discrete (Ts = 1 ms), single-precision position/velocity cascade with a
%   back-EMF current clamp, clamping anti-windup and a Stateflow supervisor.
%   The model is configured for Embedded Coder (ert.tlc) and is used both
%   as a referenced model in MotorSys (closed-loop MIL) and as a standalone
%   top model for open-loop MIL, coverage and code generation.

mdl = 'MotorCtrl';
if bdIsLoaded(mdl), close_system(mdl, 0); end
evalin('base', 'ctrl_params;');

new_system(mdl);
load_system(mdl);

%% Inports (root I/O defines the generated code interface)
inNames = {'pos_cmd','pos_meas','i_meas','vbus','temp_meas','enable_req','reset_req'};
inTypes = {'single','single','single','single','single','boolean','boolean'};
% design ranges (also enforced in simulation via SignalRangeChecking = error)
inMin = {'-10','-1000','-100','0','-50','[]','[]'};
inMax = {'10','1000','100','100','250','[]','[]'};
for k = 1:numel(inNames)
    add_block('simulink/Sources/In1', [mdl '/' inNames{k}], ...
        'OutDataTypeStr', inTypes{k}, 'SampleTime', 'Ts', 'Interpolate', 'off', ...
        'PortDimensions', '1', 'OutMin', inMin{k}, 'OutMax', inMax{k}, ...
        'Position', [30, 40+70*(k-1), 60, 54+70*(k-1)]);
end

%% Velocity estimate: vel_raw = (pos - pos_prev)/Ts ; vel = vel_prev + a*(vel_raw - vel_prev)
B('pos_prev',  'simulink/Discrete/Unit Delay',   'InitialCondition', '0');
B('dpos',      'simulink/Math Operations/Sum',   'Inputs', '+-');
B('inv_Ts',    'simulink/Math Operations/Gain',  'Gain', '1/Ts');
B('lpf_err',   'simulink/Math Operations/Sum',   'Inputs', '+-');
B('lpf_a',     'simulink/Math Operations/Gain',  'Gain', 'single(VEL_FILT_A)');
B('lpf_sum',   'simulink/Math Operations/Sum',   'Inputs', '++');
B('vel_prev',  'simulink/Discrete/Unit Delay',   'InitialCondition', '0');
L('pos_meas/1', 'pos_prev/1');
L('pos_meas/1', 'dpos/1');   L('pos_prev/1', 'dpos/2');
L('dpos/1', 'inv_Ts/1');
L('inv_Ts/1', 'lpf_err/1');  L('vel_prev/1', 'lpf_err/2');
L('lpf_err/1', 'lpf_a/1');
L('lpf_a/1', 'lpf_sum/1');   L('vel_prev/1', 'lpf_sum/2');
L('lpf_sum/1', 'vel_prev/1');

%% Supervisor (Stateflow)
add_block('sflib/Chart', [mdl '/Supervisor'], 'Position', [420 520 620 700]);
build_supervisor(mdl, 'Supervisor');

%% Outer position loop: vel_ref = sat(KP_POS*(pos_cmd - pos_meas), +-vel_limit)
B('pos_err',     'simulink/Math Operations/Sum',  'Inputs', '+-');
B('Kp_pos',      'simulink/Math Operations/Gain', 'Gain', 'KP_POS');
B('vel_lim_neg', 'simulink/Math Operations/Gain', 'Gain', '-1');
B('vel_ref_sat', 'simulink/Discontinuities/Saturation Dynamic');
L('pos_cmd/1', 'pos_err/1');  L('pos_meas/1', 'pos_err/2');
L('pos_err/1', 'Kp_pos/1');
L('Supervisor/4', 'vel_lim_neg/1');
L('Supervisor/4', 'vel_ref_sat/1'); L('Kp_pos/1', 'vel_ref_sat/2'); L('vel_lim_neg/1', 'vel_ref_sat/3');

%% Inner velocity loop: PI with clamping anti-windup and integrator reset when disabled
B('vel_err',   'simulink/Math Operations/Sum',  'Inputs', '+-');
B('Kp_vel',    'simulink/Math Operations/Gain', 'Gain', 'KP_VEL');
B('Ki_vel',    'simulink/Math Operations/Gain', 'Gain', 'KI_VEL');
B('zero_i',    'simulink/Sources/Constant',     'Value', '0', 'OutDataTypeStr', 'single');
B('aw_gate',   'simulink/Signal Routing/Switch', 'Criteria', 'u2 ~= 0');
B('vel_int',   'simulink/Discrete/Discrete-Time Integrator', ...
    'IntegratorMethod', 'Integration: Forward Euler', 'gainval', '1', ...
    'ExternalReset', 'level', 'InitialCondition', '0');
B('not_en',    'simulink/Logic and Bit Operations/Logical Operator', 'Operator', 'NOT', 'Inputs', '1');
B('u_unsat',   'simulink/Math Operations/Sum',  'Inputs', '++');
L('vel_ref_sat/1', 'vel_err/1'); L('lpf_sum/1', 'vel_err/2');
L('vel_err/1', 'Kp_vel/1');
L('vel_err/1', 'Ki_vel/1');
L('Ki_vel/1', 'aw_gate/1'); L('zero_i/1', 'aw_gate/3');
L('aw_gate/1', 'vel_int/1');
L('Supervisor/2', 'not_en/1'); L('not_en/1', 'vel_int/2');
L('Kp_vel/1', 'u_unsat/1'); L('vel_int/1', 'u_unsat/2');

%% Voltage limits: min(v_limit, VBUS_FRAC*vbus) intersected with back-EMF current clamp
B('vbus_frac',  'simulink/Math Operations/Gain', 'Gain', 'single(VBUS_FRAC)');
B('v_lim_eff',  'simulink/Math Operations/MinMax', 'Function', 'min', 'Inputs', '2');
B('v_lim_neg',  'simulink/Math Operations/Gain', 'Gain', '-1');
B('emf_hat',    'simulink/Math Operations/Gain', 'Gain', 'KE_HAT*GEAR_N');
B('r_ilim',     'simulink/Sources/Constant', 'Value', 'R_HAT*I_LIM', 'OutDataTypeStr', 'single');
B('v_hi_i',     'simulink/Math Operations/Sum', 'Inputs', '++');
B('v_lo_i',     'simulink/Math Operations/Sum', 'Inputs', '+-');
B('v_upper',    'simulink/Math Operations/MinMax', 'Function', 'min', 'Inputs', '2');
B('v_lower0',   'simulink/Math Operations/MinMax', 'Function', 'max', 'Inputs', '2');
B('v_lower',    'simulink/Math Operations/MinMax', 'Function', 'min', 'Inputs', '2');
B('v_sat',      'simulink/Discontinuities/Saturation Dynamic');
L('vbus/1', 'vbus_frac/1');
L('Supervisor/3', 'v_lim_eff/1'); L('vbus_frac/1', 'v_lim_eff/2');
L('v_lim_eff/1', 'v_lim_neg/1');
L('lpf_sum/1', 'emf_hat/1');
L('emf_hat/1', 'v_hi_i/1'); L('r_ilim/1', 'v_hi_i/2');
L('emf_hat/1', 'v_lo_i/1'); L('r_ilim/1', 'v_lo_i/2');
L('v_lim_eff/1', 'v_upper/1'); L('v_hi_i/1', 'v_upper/2');
L('v_lim_neg/1', 'v_lower0/1'); L('v_lo_i/1', 'v_lower0/2');
L('v_lower0/1', 'v_lower/1'); L('v_upper/1', 'v_lower/2');
L('v_upper/1', 'v_sat/1'); L('u_unsat/1', 'v_sat/2'); L('v_lower/1', 'v_sat/3');

%% Anti-windup clamp: stop integrating when saturated and error drives further into saturation
% saturation detected by ordered comparisons (no float equality, HISL_0016)
B('above_up',  'simulink/Logic and Bit Operations/Relational Operator', 'Operator', '>');
B('below_lo',  'simulink/Logic and Bit Operations/Relational Operator', 'Operator', '<');
B('is_sat',    'simulink/Logic and Bit Operations/Logical Operator', 'Operator', 'OR', 'Inputs', '2');
B('e_x_u',     'simulink/Math Operations/Product', 'Inputs', '2');
B('same_sign', 'simulink/Logic and Bit Operations/Compare To Zero', 'relop', '>');
B('clamp',     'simulink/Logic and Bit Operations/Logical Operator', 'Operator', 'AND', 'Inputs', '2');
B('not_clamp', 'simulink/Logic and Bit Operations/Logical Operator', 'Operator', 'NOT', 'Inputs', '1');
L('u_unsat/1', 'above_up/1'); L('v_upper/1', 'above_up/2');
L('u_unsat/1', 'below_lo/1'); L('v_lower/1', 'below_lo/2');
L('above_up/1', 'is_sat/1'); L('below_lo/1', 'is_sat/2');
L('vel_err/1', 'e_x_u/1'); L('u_unsat/1', 'e_x_u/2');
L('e_x_u/1', 'same_sign/1');
L('is_sat/1', 'clamp/1'); L('same_sign/1', 'clamp/2');
L('clamp/1', 'not_clamp/1'); L('not_clamp/1', 'aw_gate/2');

%% Output gating
B('zero_v', 'simulink/Sources/Constant', 'Value', '0', 'OutDataTypeStr', 'single');
B('v_out',  'simulink/Signal Routing/Switch', 'Criteria', 'u2 ~= 0');
L('v_sat/1', 'v_out/1'); L('Supervisor/2', 'v_out/2'); L('zero_v/1', 'v_out/3');

%% Supervisor inputs
L('enable_req/1', 'Supervisor/1');
L('reset_req/1',  'Supervisor/2');
L('i_meas/1',     'Supervisor/3');
L('vbus/1',       'Supervisor/4');
L('temp_meas/1',  'Supervisor/5');
L('pos_err/1',    'Supervisor/6');

%% Outports
outNames = {'v_cmd','mode','fault_code','vel_est'};
outTypes = {'single','uint8','uint8','single'};
outMin = {'-100','0','0','-1000'};
outMax = {'100','4','15','1000'};
for k = 1:numel(outNames)
    add_block('simulink/Sinks/Out1', [mdl '/' outNames{k}], ...
        'OutDataTypeStr', outTypes{k}, 'PortDimensions', '1', 'SampleTime', 'Ts', ...
        'OutMin', outMin{k}, 'OutMax', outMax{k}, ...
        'Position', [1400, 40+70*(k-1), 1430, 54+70*(k-1)]);
end
L('v_out/1', 'v_cmd/1');
L('Supervisor/1', 'mode/1');
L('Supervisor/5', 'fault_code/1');
L('lpf_sum/1', 'vel_est/1');

try
    Simulink.BlockDiagram.arrangeSystem(mdl);
catch
end

%% Configuration: fixed-step discrete, single tasking, Embedded Coder (ERT)
% PreLoadFcn only: Simulink Design Verifier does not accept a non-empty InitFcn
set_param(mdl, 'PreLoadFcn', 'ctrl_params;');
set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', ...
    'FixedStep', 'Ts', 'StopTime', '1', 'EnableMultiTasking', 'off');
set_param(mdl, 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Dataset', ...
    'SaveTime', 'on', 'ReturnWorkspaceOutputs', 'on', 'SignalLogging', 'off');
set_param(mdl, 'AlgebraicLoopMsg', 'error');
set_param(mdl, 'SystemTargetFile', 'ert.tlc');
set_param(mdl, 'ProdHWDeviceType', 'Intel->x86-64 (Linux 64)');
set_param(mdl, 'GenCodeOnly', 'on', 'GenerateReport', 'on', 'LaunchReport', 'off', ...
    'GenerateSampleERTMain', 'off', 'MatFileLogging', 'off', 'SupportNonFinite', 'off', ...
    'SupportContinuousTime', 'off', 'DefaultParameterBehavior', 'Inlined', ...
    'CodeInterfacePackaging', 'Nonreusable function', 'GenerateComments', 'on', ...
    'TargetLang', 'C');
try
    set_param(mdl, 'GenerateCodeMetricsReport', 'on');
catch
end
apply_hism_settings(mdl);

save_system(mdl, fullfile(outDir, [mdl '.slx']));
end

% ---- local helpers ------------------------------------------------------
function B(name, lib, varargin)
mdl = 'MotorCtrl';
add_block(lib, [mdl '/' name], varargin{:});
end

function L(src, dst)
add_line('MotorCtrl', src, dst, 'autorouting', 'smart');
end
