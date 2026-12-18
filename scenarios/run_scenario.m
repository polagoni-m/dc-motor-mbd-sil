function r = run_scenario(name, simFcn)
%RUN_SCENARIO Simulate one closed-loop MIL scenario of MotorSys.
%   r = run_scenario(name) uses sim(); r = run_scenario(name, simFcn) lets a
%   test framework supply its own simulate function (e.g. sltest.TestCase).
%   Returns controller-rate signals (r.k.*), plant signals (r.p.*), and also
%   writes the controller input/output vectors used for back-to-back testing.

if nargin < 2, simFcn = @sim; end
cat = scenario_catalog();
s = cat.(name);
evalin('base', 'plant_params; ctrl_params;');
dt = evalin('base', 'DT_PLANT');
Ts = evalin('base', 'Ts');

load_system('MotorSys');
in = Simulink.SimulationInput('MotorSys');
in = in.setExternalInput(make_external_input(s, dt));
in = in.setModelParameter('StopTime', num2str(s.stop));
out = simFcn(in);

ls = out.logsout;
r = struct('name', name, 'stop', s.stop, 'Ts', Ts);
% controller-rate signals (discrete, logged at sample hits)
ctrlSigs = {'in_pos_cmd','in_pos_meas','in_i_meas','in_vbus','in_temp_meas', ...
            'in_enable_req','in_reset_req','out_v_cmd','out_mode','out_fault_code','out_vel_est'};
for k = 1:numel(ctrlSigs)
    ts = ls.getElement(ctrlSigs{k}).Values;
    r.k.(ctrlSigs{k}) = squeeze(ts.Data);
    if k == 1, r.k.t = ts.Time; end
end
% plant signals (continuous, every solver step)
plantSigs = {'plant_pos','plant_i','plant_temp','plant_w','plant_v_app'};
for k = 1:numel(plantSigs)
    ts = ls.getElement(plantSigs{k}).Values;
    r.p.(plantSigs{k}) = squeeze(ts.Data);
    if k == 1, r.p.t = ts.Time; end
end
r.stim = s;

% keep the closed-loop run for back-to-back testing (build/ is git-ignored)
root = fileparts(fileparts(mfilename('fullpath')));
save(fullfile(root, 'build', 'b2b', [name '_cl.mat']), 'r');
end
