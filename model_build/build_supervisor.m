function build_supervisor(mdl, chartName)
%BUILD_SUPERVISOR Populate the Stateflow supervisor chart (MATLAB action language).
%
%   INIT --after(N_INIT,tick)--> OPERATIONAL{STANDBY, RUN, LIMP} --fault--> FAULT
%   FAULT --reset (enable low, faults cleared)--> OPERATIONAL (STANDBY)
%
%   Outputs: mode (0 INIT, 1 STANDBY, 2 RUN, 3 LIMP, 4 FAULT), ctrl_enable,
%   v_limit, vel_limit, fault_code (bit0 overcurrent, bit1 undervoltage,
%   bit2 over-temperature, bit3 tracking error).

rt = sfroot;
ch = rt.find('-isa', 'Stateflow.Chart', 'Path', [mdl '/' chartName]);
ch.ActionLanguage = 'MATLAB';
ch.StateMachineType = 'Classic';

nInit = evalin('base', 'N_INIT');

%% Data
addData(ch, 'enable_req', 'Input', 'boolean');
addData(ch, 'reset_req',  'Input', 'boolean');
addData(ch, 'i_meas',     'Input', 'single');
addData(ch, 'vbus',       'Input', 'single');
addData(ch, 'temp_meas',  'Input', 'single');
addData(ch, 'pos_err',    'Input', 'single');

addData(ch, 'mode',        'Output', 'uint8');
addData(ch, 'ctrl_enable', 'Output', 'boolean');
addData(ch, 'v_limit',     'Output', 'single');
addData(ch, 'vel_limit',   'Output', 'single');
addData(ch, 'fault_code',  'Output', 'uint8');

addData(ch, 'oc_cnt',  'Local', 'uint16');
addData(ch, 'uv_cnt',  'Local', 'uint16');
addData(ch, 'trk_cnt', 'Local', 'uint16');

params = {'V_MAX','single'; 'V_LIMP','single'; 'VEL_MAX','single'; 'VEL_LIMP','single'; ...
          'I_TRIP','single'; 'N_OC','uint16'; 'VBUS_MIN','single'; 'N_UV','uint16'; ...
          'T_WARN','single'; 'T_HYST','single'; 'T_TRIP','single'; ...
          'E_TRACK','single'; 'N_TRK','uint16'};
for k = 1:size(params, 1)
    addData(ch, params{k,1}, 'Parameter', params{k,2});
end

%% States
sInit = Stateflow.State(ch);
sInit.Position = [40 40 220 120];
sInit.LabelString = sprintf([ ...
    'INIT\nen:\nmode = uint8(0);\nctrl_enable = false;\n', ...
    'v_limit = single(0);\nvel_limit = single(0);\nfault_code = uint8(0);']);

sOper = Stateflow.State(ch);
sOper.Position = [40 220 900 560];
sOper.LabelString = sprintf([ ...
    'OPERATIONAL\n', ...
    'en:\noc_cnt = uint16(0);\nuv_cnt = uint16(0);\ntrk_cnt = uint16(0);\nfault_code = uint8(0);\n', ...
    'du:\n', ...
    'if abs(i_meas) > I_TRIP\n    oc_cnt = oc_cnt + uint16(1);\nelse\n    oc_cnt = uint16(0);\nend\n', ...
    'if ctrl_enable && vbus < VBUS_MIN\n    uv_cnt = uv_cnt + uint16(1);\nelse\n    uv_cnt = uint16(0);\nend\n', ...
    'if ctrl_enable && abs(pos_err) > E_TRACK\n    trk_cnt = trk_cnt + uint16(1);\nelse\n    trk_cnt = uint16(0);\nend']);

sStandby = Stateflow.State(sOper);
sStandby.Position = [380 260 200 120];
sStandby.LabelString = sprintf([ ...
    'STANDBY\nen:\nmode = uint8(1);\nctrl_enable = false;\n', ...
    'v_limit = single(0);\nvel_limit = single(0);']);

sRun = Stateflow.State(sOper);
sRun.Position = [700 260 200 120];
sRun.LabelString = sprintf([ ...
    'RUN\nen:\nmode = uint8(2);\nctrl_enable = true;\n', ...
    'v_limit = V_MAX;\nvel_limit = VEL_MAX;']);

sLimp = Stateflow.State(sOper);
sLimp.Position = [540 560 200 120];
sLimp.LabelString = sprintf([ ...
    'LIMP\nen:\nmode = uint8(3);\nctrl_enable = true;\n', ...
    'v_limit = V_LIMP;\nvel_limit = VEL_LIMP;']);

sFault = Stateflow.State(ch);
sFault.Position = [1020 220 300 300];
sFault.LabelString = sprintf([ ...
    'FAULT\nen:\nmode = uint8(4);\nctrl_enable = false;\n', ...
    'v_limit = single(0);\nvel_limit = single(0);\nfault_code = uint8(0);\n', ...
    'if oc_cnt >= N_OC\n    fault_code = fault_code + uint8(1);\nend\n', ...
    'if uv_cnt >= N_UV\n    fault_code = fault_code + uint8(2);\nend\n', ...
    'if temp_meas >= T_TRIP\n    fault_code = fault_code + uint8(4);\nend\n', ...
    'if trk_cnt >= N_TRK\n    fault_code = fault_code + uint8(8);\nend']);

%% Default transitions
defaultTransition(ch, sInit);
defaultTransition(sOper, sStandby);

%% Transitions (creation order = execution order per source)
T(ch, sInit, sOper, sprintf('after(%d,tick)', nInit), 6, 12);
T(ch, sOper, sFault, '[oc_cnt >= N_OC || uv_cnt >= N_UV || temp_meas >= T_TRIP || trk_cnt >= N_TRK]', 2, 10);
T(ch, sFault, sOper, '[reset_req && ~enable_req && abs(i_meas) < I_TRIP && vbus >= VBUS_MIN && temp_meas < T_TRIP - T_HYST]', 8, 4);

T(sOper, sStandby, sRun,     '[enable_req && vbus >= VBUS_MIN && temp_meas < T_WARN]', 2, 10);
T(sOper, sStandby, sLimp,    '[enable_req && vbus >= VBUS_MIN && temp_meas >= T_WARN]', 6, 11);
T(sOper, sRun,     sStandby, '[~enable_req]', 8, 4);
T(sOper, sRun,     sLimp,    '[temp_meas >= T_WARN]', 7, 1);
T(sOper, sLimp,    sStandby, '[~enable_req]', 10, 5);
T(sOper, sLimp,    sRun,     '[temp_meas < T_WARN - T_HYST]', 2, 5);
end

function addData(ch, name, scope, dtype)
d = Stateflow.Data(ch);
d.Name = name;
d.Scope = scope;
d.DataType = dtype;
if strcmp(scope, 'Local')
    d.Props.InitialValue = '0';
end
end

function defaultTransition(parent, dst)
t = Stateflow.Transition(parent);
t.Destination = dst;
t.DestinationOClock = 0;
x = dst.Position(1) + dst.Position(3)/2;
y = dst.Position(2);
t.SourceEndPoint = [x - 30, y - 30];
t.MidPoint = [x - 15, y - 15];
end

function T(parent, src, dst, label, srcClock, dstClock)
t = Stateflow.Transition(parent);
t.Source = src;
t.Destination = dst;
t.SourceOClock = srcClock;
t.DestinationOClock = dstClock;
t.LabelString = label;
end
