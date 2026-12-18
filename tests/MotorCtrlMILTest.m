classdef MotorCtrlMILTest < sltest.TestCase
    %MOTORCTRLMILTEST MIL tests of MotorCtrl (control law + Stateflow supervisor):
    %   closed loop in MotorSys, plus one open-loop test of the standalone model,
    %   against requirements/requirements.csv. Each test is tagged
    %   with the requirement IDs it verifies; measured values are written to
    %   build/metrics/ by record_metric and collected by run_mil_tests.

    properties (Constant)
        MODE_INIT = 0; MODE_STANDBY = 1; MODE_RUN = 2; MODE_LIMP = 3; MODE_FAULT = 4;
    end

    properties
        Cache = struct();
    end

    methods (TestClassSetup)
        function setupProject(tc)
            setup_project();
            tc.loadSystem('MotorSys');
            % Simulate every scenario once; results are shared by all tests.
            names = fieldnames(scenario_catalog());
            for i = 1:numel(names)
                tc.Cache.(names{i}) = run_scenario(names{i}, @(in) tc.simulate(in));
            end
        end
    end

    methods
        function r = scenario(tc, name)
            r = tc.Cache.(name);
        end

        function [v, mode, t] = overhaulOpenLoop(tc, vbus, temp)
            % Standalone MotorCtrl (normal mode) driven open loop: enable held
            % high, pos_cmd = 0 and pos_meas ramping at +60 rad/s, i.e. the load
            % is driven forward by an external (overhauling) torque. The
            % estimated back-EMF (KE_HAT*GEAR_N*60 = 30 V) moves the current-clamp
            % band to [25 V, 35 V], so the supervisor voltage limit and the
            % 0.95*vbus limit become the active constraint.
            tc.loadSystem('MotorCtrl');
            Ts = evalin('base', 'Ts');
            t = (0:400)' * Ts;
            vals = {zeros(size(t)), 60 * t, zeros(size(t)), vbus + 0 * t, temp + 0 * t, ...
                    true(size(t)), false(size(t))};
            names = {'pos_cmd','pos_meas','i_meas','vbus','temp_meas','enable_req','reset_req'};
            ds = Simulink.SimulationData.Dataset;
            for k = 1:numel(names)
                x = vals{k};
                if k <= 5, x = single(x); end
                ds = ds.addElement(timeseries(x, t, 'Name', names{k}), names{k});
            end
            in = Simulink.SimulationInput('MotorCtrl');
            in = in.setExternalInput(ds);
            in = in.setModelParameter('StopTime', sprintf('%.6f', t(end)));
            out = tc.simulate(in);
            v = double(squeeze(out.yout.getElement(1).Values.Data));      % v_cmd
            mode = double(squeeze(out.yout.getElement(2).Values.Data));   % mode
        end
    end

    methods (Static)
        function v = at(r, t)
            % index of controller sample at time t
            v = round(t / r.Ts) + 1;
        end
        function t = firstTime(tvec, cond)
            i = find(cond, 1, 'first');
            if isempty(i), t = NaN; else, t = tvec(i); end
        end
        function ms = toMs(dt)
            ms = round(dt * 1e3, 6);
        end
    end

    methods (Test, TestTags = {'REQ-006'})
        function initDwellAndOutputsZero(tc)
            r = tc.scenario('step');
            k = r.k;
            tStandby = tc.firstTime(k.t, k.out_mode == tc.MODE_STANDBY);
            initOk = all(k.out_mode(k.t < 0.05 - 1e-9) == tc.MODE_INIT);
            vZero = max(abs(k.out_v_cmd(k.out_mode ~= tc.MODE_RUN & k.out_mode ~= tc.MODE_LIMP)));
            n = 'initDwellAndOutputsZero'; q = {'REQ-006'};
            m1 = record_metric(n, q, 'init_dwell_ms', tc.toMs(tStandby), '==', 50, 'ms');
            m2 = record_metric(n, q, 'mode_init_before_50ms', double(initOk), '==', 1, 'bool');
            m3 = record_metric(n, q, 'max_abs_v_cmd_when_not_enabled', vZero, '<=', 0, 'V');
            tc.verifyTrue(m1.pass && m2.pass && m3.pass, 'INIT dwell / zero output');
        end
    end

    methods (Test, TestTags = {'REQ-001', 'REQ-002'})
        function positionStepResponse(tc)
            r = tc.scenario('step');
            t = r.p.t; y = r.p.plant_pos;
            after = t >= 0.2;
            overshootPct = 100 * max(0, max(y(after)) - 1) / 1;
            outside = after & abs(y - 1) > 0.02;
            tSettle = t(find(outside, 1, 'last')) - 0.2;
            [~, i12] = min(abs(t - 1.2));
            ssErr = abs(1 - y(i12));
            n = 'positionStepResponse'; q = {'REQ-001', 'REQ-002'};
            m1 = record_metric(n, q, 'overshoot_pct', overshootPct, '<=', 10, '%');
            m2 = record_metric(n, q, 'settling_time_2pct_s', tSettle, '<=', 0.5, 's');
            m3 = record_metric(n, q, 'abs_error_1s_after_step_rad', ssErr, '<=', 0.005, 'rad');
            tc.verifyTrue(m1.pass, 'overshoot');
            tc.verifyTrue(m2.pass, 'settling time');
            tc.verifyTrue(m3.pass, 'steady-state error');
        end
    end

    methods (Test, TestTags = {'REQ-004', 'REQ-005'})
        function currentAndVoltageLimitsDuringStep(tc)
            r = tc.scenario('step');
            iMax = max(abs(r.p.plant_i));
            vMax = max(abs(r.k.out_v_cmd));
            vBusRatio = max(abs(r.k.out_v_cmd) ./ double(r.k.in_vbus));
            % overload scenario: load torque beyond the current-limited torque drives the motor backwards,
            % so the back-EMF clamp is the active constraint until the fault
            ro = tc.scenario('overload');
            tF = tc.firstTime(ro.k.t, ro.k.out_mode == tc.MODE_FAULT);
            w = ro.p.t >= 0.4 & ro.p.t < tF - 0.01;
            iOv = abs(ro.p.plant_i(w));
            n = 'currentAndVoltageLimitsDuringStep'; q = {'REQ-004', 'REQ-005'};
            m1 = record_metric(n, q, 'max_abs_motor_current_A', iMax, '<=', 6, 'A');
            m2 = record_metric(n, q, 'max_abs_v_cmd_V', vMax, '<=', 22, 'V');
            m3 = record_metric(n, q, 'max_v_cmd_over_vbus', vBusRatio, '<=', 0.95 + 1e-6, '-');
            m4 = record_metric(n, q, 'max_abs_current_overload_clamped_A', max(iOv), '<=', 6, 'A');
            m5 = record_metric(n, q, 'min_abs_current_overload_clamped_A', min(iOv), '>=', 4.75, 'A');
            tc.verifyTrue(m1.pass && m2.pass && m3.pass && m4.pass && m5.pass);
        end
    end

    methods (Test, TestTags = {'REQ-003'})
        function loadDisturbanceRejection(tc)
            r = tc.scenario('disturbance');
            t = r.p.t; y = r.p.plant_pos;
            after = t >= 0.5;
            peak = max(abs(y(after)));
            outside = after & abs(y) > 0.002;
            iLast = find(outside, 1, 'last');
            if isempty(iLast), tRec = 0; else, tRec = t(iLast) - 0.5; end
            n = 'loadDisturbanceRejection'; q = {'REQ-003'};
            m1 = record_metric(n, q, 'peak_deviation_rad', peak, '<=', 0.05, 'rad');
            m2 = record_metric(n, q, 'recovery_to_0p002rad_s', tRec, '<=', 0.3, 's');
            m3 = record_metric(n, q, 'final_abs_error_rad', abs(y(end)), '<=', 0.005, 'rad');
            tc.verifyTrue(m1.pass && m2.pass && m3.pass);
        end
    end

    methods (Test, TestTags = {'REQ-007'})
        function enableDisableTiming(tc)
            r = tc.scenario('enable');
            k = r.k;
            % enable requested at 0.1 s while vbus = 15 V -> must stay STANDBY
            win = k.t >= 0.1 - 1e-9 & k.t < 0.15 - 1e-9;
            refused = all(k.out_mode(win) == tc.MODE_STANDBY);
            tRun = tc.firstTime(k.t, k.t >= 0.15 - 1e-9 & k.out_mode == tc.MODE_RUN);
            tOff = tc.firstTime(k.t, k.t >= 0.6 - 1e-9 & k.out_mode == tc.MODE_STANDBY);
            vOff = max(abs(k.out_v_cmd(k.t >= 0.6 - 1e-9 & k.t < 0.8 - 1e-9)));
            tRe = tc.firstTime(k.t, k.t >= 0.8 - 1e-9 & k.out_mode == tc.MODE_RUN);
            n = 'enableDisableTiming'; q = {'REQ-007'};
            m1 = record_metric(n, q, 'enable_refused_while_vbus_low', double(refused), '==', 1, 'bool');
            m2 = record_metric(n, q, 'enable_to_run_latency_ms', tc.toMs(tRun - 0.15), '<=', 2, 'ms');
            m3 = record_metric(n, q, 'disable_to_standby_latency_ms', tc.toMs(tOff - 0.6), '<=', 2, 'ms');
            m4 = record_metric(n, q, 'max_abs_v_cmd_after_disable_V', vOff, '<=', 0, 'V');
            m5 = record_metric(n, q, 'reenable_to_run_latency_ms', tc.toMs(tRe - 0.8), '<=', 2, 'ms');
            tc.verifyTrue(m1.pass && m2.pass && m3.pass && m4.pass && m5.pass);
        end
    end

    methods (Test, TestTags = {'REQ-008'})
        function overcurrentGlitchDoesNotTrip(tc)
            r = tc.scenario('overcurrent');
            k = r.k;
            win = k.t >= 0.3 - 1e-9 & k.t < 0.5 - 1e-9;
            n = 'overcurrentGlitchDoesNotTrip'; q = {'REQ-008'};
            m1 = record_metric(n, q, 'fault_samples_during_3ms_glitch', sum(k.out_mode(win) == tc.MODE_FAULT), '==', 0, 'samples');
            tc.verifyTrue(m1.pass);
        end

        function overcurrentTrips(tc)
            r = tc.scenario('overcurrent');
            k = r.k;
            tF = tc.firstTime(k.t, k.t >= 0.5 - 1e-9 & k.out_mode == tc.MODE_FAULT);
            code = k.out_fault_code(tc.at(r, tF));
            inFault = k.out_mode == tc.MODE_FAULT;
            n = 'overcurrentTrips'; q = {'REQ-008'};
            m1 = record_metric(n, q, 'detection_latency_ms', tc.toMs(tF - 0.5), '<=', 10, 'ms');
            m2 = record_metric(n, q, 'fault_code', double(code), '==', 1, 'bitmask');
            m3 = record_metric(n, q, 'max_abs_v_cmd_in_fault_V', max(abs(k.out_v_cmd(inFault))), '<=', 0, 'V');
            tc.verifyTrue(m1.pass && m2.pass && m3.pass);
        end
    end

    methods (Test, TestTags = {'REQ-013'})
        function faultLatchAndReset(tc)
            r = tc.scenario('overcurrent');
            k = r.k;
            % reset pulse at 0.75 s with enable still high must be ignored
            heldThroughBadReset = all(k.out_mode(k.t >= 0.75 - 1e-9 & k.t < 0.9 - 1e-9) == tc.MODE_FAULT);
            tStby = tc.firstTime(k.t, k.t >= 0.9 - 1e-9 & k.out_mode == tc.MODE_STANDBY);
            codeAfter = k.out_fault_code(tc.at(r, tStby));
            tRun = tc.firstTime(k.t, k.t >= 1.0 - 1e-9 & k.out_mode == tc.MODE_RUN);
            n = 'faultLatchAndReset'; q = {'REQ-013'};
            m1 = record_metric(n, q, 'fault_held_through_reset_with_enable_high', double(heldThroughBadReset), '==', 1, 'bool');
            m2 = record_metric(n, q, 'reset_to_standby_latency_ms', tc.toMs(tStby - 0.9), '<=', 2, 'ms');
            m3 = record_metric(n, q, 'fault_code_after_reset', double(codeAfter), '==', 0, 'bitmask');
            m4 = record_metric(n, q, 'reenable_after_reset_latency_ms', tc.toMs(tRun - 1.0), '<=', 2, 'ms');
            tc.verifyTrue(m1.pass && m2.pass && m3.pass && m4.pass);
        end
    end

    methods (Test, TestTags = {'REQ-009'})
        function undervoltageTrip(tc)
            r = tc.scenario('undervoltage');
            k = r.k;
            dip = k.t >= 0.3 - 1e-9 & k.t < 0.5 - 1e-9;
            tF = tc.firstTime(k.t, k.t >= 0.5 - 1e-9 & k.out_mode == tc.MODE_FAULT);
            code = k.out_fault_code(tc.at(r, tF));
            n = 'undervoltageTrip'; q = {'REQ-009'};
            m1 = record_metric(n, q, 'fault_samples_during_5ms_dip', sum(k.out_mode(dip) == tc.MODE_FAULT), '==', 0, 'samples');
            m2 = record_metric(n, q, 'detection_latency_ms', tc.toMs(tF - 0.5), '<=', 15, 'ms');
            m3 = record_metric(n, q, 'fault_code', double(code), '==', 2, 'bitmask');
            tc.verifyTrue(m1.pass && m2.pass && m3.pass);
        end
    end

    methods (Test, TestTags = {'REQ-010', 'REQ-004'})
        function limpModeLimitsAndRecovery(tc)
            r = tc.scenario('limp');
            k = r.k;
            tL = tc.firstTime(k.t, k.t >= 0.6 - 1e-9 & k.out_mode == tc.MODE_LIMP);
            inLimp = k.out_mode == tc.MODE_LIMP;
            vMaxLimp = max(abs(k.out_v_cmd(inLimp)));
            velMaxLimp = max(abs(k.out_vel_est(inLimp & k.t >= 0.8)));
            % 1.5-1.7 s: temperature inside the 75-80 degC hysteresis band
            band = k.t >= 1.5 - 1e-9 & k.t < 1.7 - 1e-9;
            heldInBand = all(k.out_mode(band) == tc.MODE_LIMP);
            tempBand = double(k.in_temp_meas(band));
            tR = tc.firstTime(k.t, k.t >= 1.5 - 1e-9 & k.out_mode == tc.MODE_RUN);
            tempAtExit = double(k.in_temp_meas(tc.at(r, tR)));
            n = 'limpModeLimitsAndRecovery'; q = {'REQ-010', 'REQ-004'};
            m1 = record_metric(n, q, 'limp_entry_latency_ms', tc.toMs(tL - 0.6), '<=', 2, 'ms');
            m2 = record_metric(n, q, 'max_abs_v_cmd_in_limp_V', vMaxLimp, '<=', 12, 'V');
            m3 = record_metric(n, q, 'max_abs_vel_est_in_limp_move_rad_s', velMaxLimp, '<=', 5.5, 'rad/s');
            m4 = record_metric(n, q, 'limp_held_while_temp_75_to_80degC', double(heldInBand), '==', 1, 'bool');
            m5 = record_metric(n, q, 'min_temp_in_hysteresis_window_degC', min(tempBand), '>=', 75, 'degC');
            m6 = record_metric(n, q, 'max_temp_in_hysteresis_window_degC', max(tempBand), '<=', 80, 'degC');
            m7 = record_metric(n, q, 'limp_exit_latency_ms', tc.toMs(tR - 1.7), '<=', 2, 'ms');
            m8 = record_metric(n, q, 'temp_at_limp_exit_degC', tempAtExit, '<=', 75, 'degC');
            tc.verifyTrue(m1.pass && m2.pass && m3.pass && m4.pass && m5.pass && m6.pass && m7.pass && m8.pass);
        end
    end

    methods (Test, TestTags = {'REQ-011'})
        function overtemperatureTrip(tc)
            r = tc.scenario('overtemp');
            k = r.k;
            tF = tc.firstTime(k.t, k.out_mode == tc.MODE_FAULT);
            code = k.out_fault_code(tc.at(r, tF));
            n = 'overtemperatureTrip'; q = {'REQ-011'};
            m1 = record_metric(n, q, 'detection_latency_ms', tc.toMs(tF - 0.4), '<=', 2, 'ms');
            m2 = record_metric(n, q, 'fault_code', double(code), '==', 4, 'bitmask');
            tc.verifyTrue(m1.pass && m2.pass);
        end
    end

    methods (Test, TestTags = {'REQ-012'})
        function trackingErrorFault(tc)
            r = tc.scenario('overload');
            k = r.k;
            err = abs(double(k.in_pos_cmd) - double(k.in_pos_meas));
            tExceed = tc.firstTime(k.t, err > 0.5 & k.out_mode == tc.MODE_RUN);
            tF = tc.firstTime(k.t, k.out_mode == tc.MODE_FAULT);
            code = k.out_fault_code(tc.at(r, tF));
            inFault = k.out_mode == tc.MODE_FAULT;
            n = 'trackingErrorFault'; q = {'REQ-012'};
            m1 = record_metric(n, q, 'exceed_to_fault_ms', tc.toMs(tF - tExceed), '<=', 502, 'ms');
            m2 = record_metric(n, q, 'exceed_to_fault_ms_min', tc.toMs(tF - tExceed), '>=', 500, 'ms');
            m3 = record_metric(n, q, 'fault_code', double(code), '==', 8, 'bitmask');
            m4 = record_metric(n, q, 'max_abs_v_cmd_in_fault_V', max(abs(k.out_v_cmd(inFault))), '<=', 0, 'V');
            tc.verifyTrue(m1.pass && m2.pass && m3.pass && m4.pass);
        end
    end

    methods (Test, TestTags = {'REQ-004'})
        function voltageLimitsOpenLoopOverhauling(tc)
            % In the closed-loop scenarios the back-EMF current clamp keeps
            % |v_cmd| far below the 22 V / 12 V / 0.95*vbus limits, so those
            % limits are exercised here, open loop, with an overhauling motion.
            % Each limit must be reached (it is the active constraint) and
            % never exceeded.
            cases = {'run',    24, 25, 22, tc.MODE_RUN;
                     'limp',   24, 85, 12, tc.MODE_LIMP;
                     'vbus20', 20, 25, 19, tc.MODE_RUN};
            n = 'voltageLimitsOpenLoopOverhauling'; q = {'REQ-004'};
            ok = true;
            for c = 1:size(cases, 1)
                [v, mode, t] = tc.overhaulOpenLoop(cases{c, 2}, cases{c, 3});
                lim = cases{c, 4};
                win = t >= 0.2 - 1e-9;
                m1 = record_metric(n, q, ['max_abs_v_cmd_' cases{c, 1} '_V'], max(abs(v)), '<=', lim, 'V');
                m2 = record_metric(n, q, ['min_v_cmd_' cases{c, 1} '_after_0p2s_V'], min(v(win)), '>=', lim, 'V');
                m3 = record_metric(n, q, ['mode_' cases{c, 1}], mode(end), '==', cases{c, 5}, 'enum');
                ok = ok && m1.pass && m2.pass && m3.pass;
            end
            tc.verifyTrue(ok, 'voltage limits reached and not exceeded');
        end
    end
end
