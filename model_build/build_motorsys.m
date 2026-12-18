function build_motorsys(outDir)
%BUILD_MOTORSYS Build the closed-loop MIL model: DC motor plant + referenced MotorCtrl.
%   Plant: armature RL circuit, rigid inertia + viscous friction, gearbox,
%   first-order winding thermal model, quantised encoder, current sensor with
%   injectable bias, temperature sensor with injectable bias.
%   Root inports are test stimuli (piecewise constant, Interpolate = off).

mdl = 'MotorSys';
if bdIsLoaded(mdl), close_system(mdl, 0); end
evalin('base', 'plant_params; ctrl_params;');

new_system(mdl);
load_system(mdl);

%% Stimulus inports
stim = {'pos_cmd','enable_req','reset_req','load_torque','vbus','i_bias','temp_bias'};
for k = 1:numel(stim)
    add_block('simulink/Sources/In1', [mdl '/' stim{k}], 'Interpolate', 'off', ...
        'Position', [30, 40+60*(k-1), 60, 54+60*(k-1)]);
end

%% Controller (referenced model, normal mode)
add_block('simulink/Ports & Subsystems/Model', [mdl '/Ctrl'], ...
    'ModelName', 'MotorCtrl', 'SimulationMode', 'Normal', 'Position', [600 100 760 400]);

%% Plant blocks (grouped into a subsystem afterwards)
plant = {};
plant{end+1} = P('v_dbl',     'simulink/Signal Attributes/Data Type Conversion', 'OutDataTypeStr', 'double');
plant{end+1} = P('vbus_neg',  'simulink/Math Operations/Gain', 'Gain', '-1');
plant{end+1} = P('v_app',     'simulink/Discontinuities/Saturation Dynamic');
plant{end+1} = P('R_i',       'simulink/Math Operations/Gain', 'Gain', 'R_A');
plant{end+1} = P('Ke_w',      'simulink/Math Operations/Gain', 'Gain', 'K_E');
plant{end+1} = P('v_sum',     'simulink/Math Operations/Sum', 'Inputs', '+--');
plant{end+1} = P('inv_L',     'simulink/Math Operations/Gain', 'Gain', '1/L_A');
plant{end+1} = P('i_int',     'simulink/Continuous/Integrator', 'InitialCondition', '0');
plant{end+1} = P('Kt_i',      'simulink/Math Operations/Gain', 'Gain', 'K_T');
plant{end+1} = P('B_w',       'simulink/Math Operations/Gain', 'Gain', 'B_M');
plant{end+1} = P('load_ref',  'simulink/Math Operations/Gain', 'Gain', '1/N_GEAR_PLANT');
plant{end+1} = P('t_sum',     'simulink/Math Operations/Sum', 'Inputs', '+--');
plant{end+1} = P('inv_J',     'simulink/Math Operations/Gain', 'Gain', '1/J_M');
plant{end+1} = P('w_int',     'simulink/Continuous/Integrator', 'InitialCondition', '0');
plant{end+1} = P('th_int',    'simulink/Continuous/Integrator', 'InitialCondition', '0');
plant{end+1} = P('to_load',   'simulink/Math Operations/Gain', 'Gain', '1/N_GEAR_PLANT');
plant{end+1} = P('enc_q',     'simulink/Discontinuities/Quantizer', 'QuantizationInterval', '2*pi/ENC_CPR');
plant{end+1} = P('enc_load',  'simulink/Math Operations/Gain', 'Gain', '1/N_GEAR_PLANT');
plant{end+1} = P('i_sense',   'simulink/Math Operations/Sum', 'Inputs', '++');
plant{end+1} = P('i_sq',      'simulink/Math Operations/Product', 'Inputs', '2');
plant{end+1} = P('Ri2',       'simulink/Math Operations/Gain', 'Gain', 'R_A');
plant{end+1} = P('T_amb',     'simulink/Sources/Constant', 'Value', 'T_AMB');
plant{end+1} = P('dT',        'simulink/Math Operations/Sum', 'Inputs', '+-');
plant{end+1} = P('inv_Rth',   'simulink/Math Operations/Gain', 'Gain', '1/R_TH');
plant{end+1} = P('p_net',     'simulink/Math Operations/Sum', 'Inputs', '+-');
plant{end+1} = P('inv_Cth',   'simulink/Math Operations/Gain', 'Gain', '1/C_TH');
plant{end+1} = P('T_int',     'simulink/Continuous/Integrator', 'InitialCondition', 'T_AMB');
plant{end+1} = P('temp_sense','simulink/Math Operations/Sum', 'Inputs', '++');

% electrical
L('Ctrl/1', 'v_dbl/1');
L('vbus/1', 'vbus_neg/1');
L('vbus/1', 'v_app/1'); L('v_dbl/1', 'v_app/2'); L('vbus_neg/1', 'v_app/3');
L('v_app/1', 'v_sum/1'); L('R_i/1', 'v_sum/2'); L('Ke_w/1', 'v_sum/3');
L('v_sum/1', 'inv_L/1'); L('inv_L/1', 'i_int/1');
L('i_int/1', 'R_i/1');
% mechanical
L('i_int/1', 'Kt_i/1'); L('w_int/1', 'B_w/1'); L('load_torque/1', 'load_ref/1');
L('Kt_i/1', 't_sum/1'); L('B_w/1', 't_sum/2'); L('load_ref/1', 't_sum/3');
L('t_sum/1', 'inv_J/1'); L('inv_J/1', 'w_int/1'); L('w_int/1', 'th_int/1');
L('w_int/1', 'Ke_w/1');
L('th_int/1', 'to_load/1');
% sensors
L('th_int/1', 'enc_q/1'); L('enc_q/1', 'enc_load/1');
L('i_int/1', 'i_sense/1'); L('i_bias/1', 'i_sense/2');
% thermal
L('i_int/1', 'i_sq/1'); L('i_int/1', 'i_sq/2'); L('i_sq/1', 'Ri2/1');
L('T_int/1', 'dT/1'); L('T_amb/1', 'dT/2'); L('dT/1', 'inv_Rth/1');
L('Ri2/1', 'p_net/1'); L('inv_Rth/1', 'p_net/2');
L('p_net/1', 'inv_Cth/1'); L('inv_Cth/1', 'T_int/1');
L('T_int/1', 'temp_sense/1'); L('temp_bias/1', 'temp_sense/2');

%% Controller input sampling: ZOH at Ts + cast to controller data types
ctrlIn = {'pos_cmd','pos_cmd/1','single'; 'pos_meas','enc_load/1','single'; ...
          'i_meas','i_sense/1','single'; 'vbus','vbus/1','single'; ...
          'temp_meas','temp_sense/1','single'; 'enable_req','enable_req/1','boolean'; ...
          'reset_req','reset_req/1','boolean'};
for k = 1:size(ctrlIn, 1)
    zoh = ['zoh_' ctrlIn{k,1}];
    dtc = ['in_' ctrlIn{k,1}];
    add_block('simulink/Discrete/Zero-Order Hold', [mdl '/' zoh], 'SampleTime', 'Ts');
    add_block('simulink/Signal Attributes/Data Type Conversion', [mdl '/' dtc], ...
        'OutDataTypeStr', ctrlIn{k,3});
    L(ctrlIn{k,2}, [zoh '/1']);
    L([zoh '/1'], [dtc '/1']);
    L([dtc '/1'], sprintf('Ctrl/%d', k));
    logPort([mdl '/' dtc], 1, dtc);
end

%% Logging
logPort([mdl '/Ctrl'], 1, 'out_v_cmd');
logPort([mdl '/Ctrl'], 2, 'out_mode');
logPort([mdl '/Ctrl'], 3, 'out_fault_code');
logPort([mdl '/Ctrl'], 4, 'out_vel_est');
logPort([mdl '/to_load'], 1, 'plant_pos');
logPort([mdl '/i_int'], 1, 'plant_i');
logPort([mdl '/T_int'], 1, 'plant_temp');
logPort([mdl '/w_int'], 1, 'plant_w');
logPort([mdl '/v_app'], 1, 'plant_v_app');

%% Group plant into a subsystem
try
    h = cellfun(@(n) get_param([mdl '/' n], 'Handle'), plant);
    Simulink.BlockDiagram.createSubsystem(h);
    sub = find_system(mdl, 'SearchDepth', 1, 'BlockType', 'SubSystem');
    set_param(sub{1}, 'Name', 'Plant');
catch err
    warning('build_motorsys:subsystem', 'Plant left at top level: %s', err.message);
end
try
    Simulink.BlockDiagram.arrangeSystem(mdl);
catch
end

%% Configuration
set_param(mdl, 'PreLoadFcn', 'plant_params; ctrl_params;', 'InitFcn', 'plant_params; ctrl_params;');
set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'ode4', 'FixedStep', 'DT_PLANT', ...
    'StopTime', '1', 'EnableMultiTasking', 'off');
set_param(mdl, 'SignalLogging', 'on', 'SignalLoggingName', 'logsout', ...
    'SaveFormat', 'Dataset', 'ReturnWorkspaceOutputs', 'on', 'SaveOutput', 'off', 'SaveTime', 'off');
set_param(mdl, 'AlgebraicLoopMsg', 'error');
save_system(mdl, fullfile(outDir, [mdl '.slx']));
end

function name = P(name, lib, varargin)
add_block(lib, ['MotorSys/' name], varargin{:});
end

function L(src, dst)
add_line('MotorSys', src, dst, 'autorouting', 'smart');
end

function logPort(blk, port, name)
ph = get_param(blk, 'PortHandles');
set_param(ph.Outport(port), 'DataLogging', 'on', ...
    'DataLoggingNameMode', 'Custom', 'DataLoggingName', name);
end
