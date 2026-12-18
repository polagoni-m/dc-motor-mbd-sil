function [ds, t] = ctrl_input_dataset(r)
%CTRL_INPUT_DATASET Build a MotorCtrl root-inport Dataset from a closed-loop run.
%   The controller inputs logged at 1 kHz inside MotorSys are replayed
%   open-loop into the standalone MotorCtrl model (and, as CSV, into the
%   generated C code) so MIL and SIL see bit-identical stimuli.
N = numel(r.k.t);
t = (0:N-1)' * r.Ts;
names = {'pos_cmd','pos_meas','i_meas','vbus','temp_meas','enable_req','reset_req'};
ds = Simulink.SimulationData.Dataset;
for k = 1:numel(names)
    v = r.k.(['in_' names{k}]);
    if k <= 5, v = single(v); else, v = logical(v); end
    ds = ds.addElement(timeseries(v(:), t, 'Name', names{k}), names{k});
end
end
