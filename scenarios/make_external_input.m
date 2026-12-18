function ds = make_external_input(s, dt)
%MAKE_EXTERNAL_INPUT Convert a scenario struct into a Dataset for MotorSys root inports.
%   Breakpoints after t = 0 are moved dt/2 earlier so that the value is held
%   before the controller samples at the nominal event time.

order = {'pos_cmd','enable_req','reset_req','load_torque','vbus','i_bias','temp_bias'};
ds = Simulink.SimulationData.Dataset;
for k = 1:numel(order)
    tab = s.(order{k});
    t = tab(:,1);
    t(t > 0) = t(t > 0) - dt/2;
    % extend to stop time so the last value is held
    t = [t; s.stop + 1];
    v = [tab(:,2); tab(end,2)];
    ts = timeseries(v, t, 'Name', order{k});
    ds = ds.addElement(ts, order{k});
end
end
