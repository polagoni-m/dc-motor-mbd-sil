function summary = run_b2b_mil()
%RUN_B2B_MIL Open-loop MIL reference for back-to-back testing.
%   For every closed-loop scenario: replay the logged controller inputs into
%   the standalone MotorCtrl model (normal mode), check that its outputs equal
%   the referenced-model outputs from the closed-loop run, and write
%   build/b2b/<scenario>_in.csv and <scenario>_mil_out.csv for the SIL harness.
root = setup_project();
b2bDir = fullfile(root, 'build', 'b2b');
load_system('MotorCtrl');
names = fieldnames(scenario_catalog());
outNames = {'v_cmd','mode','fault_code','vel_est'};
inNames = {'pos_cmd','pos_meas','i_meas','vbus','temp_meas','enable_req','reset_req'};
summary = struct('scenario', {}, 'samples', {}, 'max_abs_diff_closed_vs_open_loop', {});
for s = 1:numel(names)
    S = load(fullfile(b2bDir, [names{s} '_cl.mat']));
    r = S.r;
    [ds, t] = ctrl_input_dataset(r);
    in = Simulink.SimulationInput('MotorCtrl');
    in = in.setExternalInput(ds);
    in = in.setModelParameter('StopTime', sprintf('%.6f', t(end)));
    out = sim(in);
    N = numel(t);
    Y = zeros(N, numel(outNames));
    worst = 0;
    for k = 1:numel(outNames)
        y = squeeze(out.yout.getElement(k).Values.Data);   % root outport order
        assert(numel(y) == N, 'sample count mismatch in %s/%s', names{s}, outNames{k});
        Y(:, k) = double(y);
        worst = max(worst, max(abs(double(y) - double(r.k.(['out_' outNames{k}])))));
    end
    % inputs CSV (single values printed with 9 significant digits round-trip exactly)
    fid = fopen(fullfile(b2bDir, [names{s} '_in.csv']), 'w');
    fprintf(fid, 'k,%s\n', strjoin(inNames, ','));
    X = zeros(N, numel(inNames));
    for k = 1:numel(inNames)
        X(:, k) = double(ds.getElement(inNames{k}).Data);
    end
    fprintf(fid, ['%d' repmat(',%.9g', 1, numel(inNames)) '\n'], [(0:N-1)' X]');
    fclose(fid);
    fid = fopen(fullfile(b2bDir, [names{s} '_mil_out.csv']), 'w');
    fprintf(fid, 'k,%s\n', strjoin(outNames, ','));
    fprintf(fid, ['%d' repmat(',%.9g', 1, numel(outNames)) '\n'], [(0:N-1)' Y]');
    fclose(fid);
    summary(end+1) = struct('scenario', names{s}, 'samples', N, ...
        'max_abs_diff_closed_vs_open_loop', worst); %#ok<AGROW>
    fprintf('%-14s N=%5d  closed-loop vs open-loop max |diff| = %g\n', names{s}, N, worst);
end
f = fullfile(root, 'results', 'mil_openloop_consistency.json');
fid = fopen(f, 'w'); fwrite(fid, jsonencode(struct('scenarios', summary), 'PrettyPrint', true)); fclose(fid);
end
