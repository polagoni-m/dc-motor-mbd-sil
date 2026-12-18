# DC motor servo: model-based design with Stateflow, Embedded Coder and MIL/SIL back-to-back testing

A small but complete model-based design (MBD) workflow for a DC motor position
servo, built in MATLAB/Simulink R2026b:

- **Plant model** in Simulink: armature RL circuit, inertia + viscous friction,
  10:1 gearbox, winding thermal model, quantised encoder, current and
  temperature sensors with fault-injection inputs.
- **Controller as a separate referenced model** (`MotorCtrl`): discrete 1 kHz,
  single precision. P position loop -> PI velocity loop with clamping
  anti-windup, back-EMF based current clamp, bus-voltage limiting.
- **Supervisory logic in Stateflow**: `INIT -> OPERATIONAL{STANDBY, RUN, LIMP} -> FAULT`
  with debounced overcurrent / undervoltage / tracking-error detection,
  over-temperature derating (LIMP) and trip, and latched faults with a reset
  handshake.
- **Requirements** (`requirements/requirements.csv`) linked to
  **MIL tests** written as Simulink Test `sltest.TestCase` classes and tagged
  with requirement IDs; a traceability matrix is generated from the results.
- **Embedded Coder** (ERT) code generation of the controller, then a host-PC
  **software-in-the-loop back-to-back** check: the generated C is compiled with
  gcc (Ubuntu under WSL2) and replayed against the MIL-logged controller inputs;
  outputs are compared sample by sample against MIL. Simulink's built-in SIL
  simulation mode is not used (see "How SIL is done here").
- **Simulink Coverage** (decision / condition / MC/DC), **Model Advisor**
  high-integrity checks (Simulink Check), and static metrics of the generated
  code.

Everything is built from `.m` scripts; `.slx` files, the `slprj` cache,
generated code and SIL binaries are created under `build/` and are not committed.
All numbers below are rendered by `tools/make_report.py` from the files in
`results/`, and `pytest` checks that the tables match those files.

## Architecture

```
 test stimuli (root inports)          MotorSys.slx (closed-loop MIL, ode4 @ 0.1 ms)
 pos_cmd, enable_req, reset_req,  +-------------------------------------------------+
 load_torque, vbus, i_bias,  ---> |  ZOH 1 ms + cast   +------------------------+    |
 temp_bias                        |  ---------------->  | Ctrl: Model block      |    |
                                  |                     |  -> MotorCtrl.slx      |    |
                                  |                     |  (referenced, normal)  |    |
                                  |  Plant subsystem    +-----------+------------+    |
                                  |  RL + inertia +      v_cmd      |                 |
                                  |  gearbox + thermal <------------+                 |
                                  |  + sensors ------> pos_meas, i_meas, temp_meas    |
                                  +-------------------------------------------------+

 MotorCtrl (1 kHz, single):  pos loop (P) -> vel_ref sat(+-vel_limit) -> vel loop (PI, clamp AW)
                             -> voltage sat [min(v_limit, 0.95 vbus) and back-EMF +- R*I_LIM]
                             -> gate (ctrl_enable)
                             Supervisor chart -> mode, ctrl_enable, v_limit, vel_limit, fault_code
```

### Supervisor chart

| State | Output | Leaves when |
|---|---|---|
| INIT | mode 0, output disabled | after 50 ticks -> OPERATIONAL/STANDBY |
| STANDBY | mode 1, output disabled | enable_req and vbus >= 18 V -> RUN (or LIMP if temp >= 80 degC) |
| RUN | mode 2, 22 V / 20 rad/s limits | enable_req low -> STANDBY; temp >= 80 degC -> LIMP |
| LIMP | mode 3, 12 V / 5 rad/s limits | enable_req low -> STANDBY; temp < 75 degC -> RUN |
| FAULT | mode 4, output disabled, fault_code bitmask | reset_req with enable_req low and all conditions cleared -> STANDBY |

OPERATIONAL -> FAULT on: |i_meas| > 8 A for 5 samples (bit0), vbus < 18 V for
10 samples while enabled (bit1), temp >= 100 degC (bit2), |position error| >
0.5 rad for 500 samples while enabled (bit3). Thresholds live in
`params/ctrl_params.m` and are inlined into the generated code.

## Workflow

| Step | Script | Output |
|---|---|---|
| Record MATLAB release, products, `license('test')` | `scripts/record_environment.m` | `results/environment_matlab.json` |
| Build models from code | `scripts/build_models.m` | `build/models/MotorCtrl.slx`, `MotorSys.slx` |
| MIL tests (closed loop + one open-loop controller test) | `scripts/run_mil_tests.m`, `tests/MotorCtrlMILTest.m` | `results/mil_results.json` |
| Open-loop MIL reference + B2B vectors | `scripts/run_b2b_mil.m` | `build/b2b/*.csv`, `results/mil_openloop_consistency.json` |
| Coverage | `scripts/run_coverage.m` | `results/coverage.json` |
| Code generation (ERT) | `scripts/run_codegen.m` | `build/codegen/MotorCtrl_ert_rtw/`, `results/codegen.json` |
| Model Advisor | `scripts/run_model_advisor.m` | `results/model_advisor.json` |
| SIL build + run + back-to-back + code metrics | `sil/run_sil.sh` | `results/b2b_results.json`, `results/code_metrics.json`, `results/sil_toolchain.json` |
| Report | `tools/make_report.py` | `results/summary.md`, `results/traceability.md`, this README |

### How SIL is done here

Simulink's built-in SIL simulation mode needs a MATLAB-supported C compiler on
the Windows host (MinGW-w64 or MSVC); none was installed on the development PC
(`matlab_c_compilers_installed: 0` in `results/environment_matlab.json`). So the
equivalent check is done explicitly:

1. During closed-loop MIL, the controller inputs are logged at the 1 kHz
   controller rate.
2. The standalone `MotorCtrl` model is re-simulated open loop with those inputs
   (this also checks that the referenced-model outputs in the closed loop are
   identical to the standalone model).
3. Embedded Coder generates `MotorCtrl.c/.h` for an x86-64 Linux host
   (`ProdHWDeviceType`), and `sil/sil_harness.c` calls `MotorCtrl_initialize()`
   and `MotorCtrl_step()` once per row of the same input vectors, through the
   generated root I/O structures.
4. `tools/b2b_compare.py` compares SIL against MIL sample by sample.

Code is compiled with `-ffp-contract=off` so the compiler does not fuse
multiply-adds, which would change single-precision rounding versus the model.

## Results

<!-- RESULTS:BEGIN (generated by tools/make_report.py, do not edit) -->
**MIL:** 13/13 tests passed (8 closed-loop scenarios plus an open-loop controller test of the voltage limits). **Requirements:** 15/15 verified. **MIL vs SIL:** 10708 samples, max |error| v_cmd = 0 V, vel_est = 0 rad/s, mode/fault_code mismatches = 0/0.

### MIL tests (Simulink Test `sltest.TestCase`)

| Test | Requirements | Measured (limit) | Result |
|---|---|---|---|
| voltageLimitsOpenLoopOverhauling | REQ-004 | max_abs_v_cmd_run_V = 22 V (<= 22); min_v_cmd_run_after_0p2s_V = 22 V (>= 22); mode_run = 2 enum (== 2); max_abs_v_cmd_limp_V = 12 V (<= 12); min_v_cmd_limp_after_0p2s_V = 12 V (>= 12); mode_limp = 3 enum (== 3); max_abs_v_cmd_vbus20_V = 19 V (<= 19); min_v_cmd_vbus20_after_0p2s_V = 19 V (>= 19); mode_vbus20 = 2 enum (== 2) | PASS |
| trackingErrorFault | REQ-012 | exceed_to_fault_ms = 500 ms (<= 502); exceed_to_fault_ms_min = 500 ms (>= 500); fault_code = 8 bitmask (== 8); max_abs_v_cmd_in_fault_V = 0 V (<= 0) | PASS |
| overtemperatureTrip | REQ-011 | detection_latency_ms = 0 ms (<= 2); fault_code = 4 bitmask (== 4) | PASS |
| limpModeLimitsAndRecovery | REQ-004, REQ-010 | limp_entry_latency_ms = 0 ms (<= 2); max_abs_v_cmd_in_limp_V = 5.919 V (<= 12); max_abs_vel_est_in_limp_move_rad_s = 4.977 rad/s (<= 5.5); limp_held_while_temp_75_to_80degC = 1 bool (== 1); min_temp_in_hysteresis_window_degC = 77.57 degC (>= 75); max_temp_in_hysteresis_window_degC = 77.59 degC (<= 80); limp_exit_latency_ms = 0 ms (<= 2); temp_at_limp_exit_degC = 70.57 degC (<= 75) | PASS |
| undervoltageTrip | REQ-009 | fault_samples_during_5ms_dip = 0 samples (== 0); detection_latency_ms = 10 ms (<= 15); fault_code = 2 bitmask (== 2) | PASS |
| faultLatchAndReset | REQ-013 | fault_held_through_reset_with_enable_high = 1 bool (== 1); reset_to_standby_latency_ms = 0 ms (<= 2); fault_code_after_reset = 0 bitmask (== 0); reenable_after_reset_latency_ms = 0 ms (<= 2) | PASS |
| overcurrentGlitchDoesNotTrip | REQ-008 | fault_samples_during_3ms_glitch = 0 samples (== 0) | PASS |
| overcurrentTrips | REQ-008 | detection_latency_ms = 5 ms (<= 10); fault_code = 1 bitmask (== 1); max_abs_v_cmd_in_fault_V = 0 V (<= 0) | PASS |
| enableDisableTiming | REQ-007 | enable_refused_while_vbus_low = 1 bool (== 1); enable_to_run_latency_ms = 0 ms (<= 2); disable_to_standby_latency_ms = 0 ms (<= 2); max_abs_v_cmd_after_disable_V = 0 V (<= 0); reenable_to_run_latency_ms = 0 ms (<= 2) | PASS |
| loadDisturbanceRejection | REQ-003 | peak_deviation_rad = 0.009801 rad (<= 0.05); recovery_to_0p002rad_s = 0.197 s (<= 0.3); final_abs_error_rad = 3.69e-05 rad (<= 0.005) | PASS |
| currentAndVoltageLimitsDuringStep | REQ-004, REQ-005 | max_abs_motor_current_A = 4.698 A (<= 6); max_abs_v_cmd_V = 8.841 V (<= 22); max_v_cmd_over_vbus = 0.3684 - (<= 0.95); max_abs_current_overload_clamped_A = 5.919 A (<= 6); min_abs_current_overload_clamped_A = 5.202 A (>= 4.75) | PASS |
| positionStepResponse | REQ-001, REQ-002 | overshoot_pct = 0 % (<= 10); settling_time_2pct_s = 0.2853 s (<= 0.5); abs_error_1s_after_step_rad = 3.19e-05 rad (<= 0.005) | PASS |
| initDwellAndOutputsZero | REQ-006 | init_dwell_ms = 50 ms (== 50); mode_init_before_50ms = 1 bool (== 1); max_abs_v_cmd_when_not_enabled = 0 V (<= 0) | PASS |

### Back-to-back MIL vs SIL (generated C on the host PC)

Tolerance: |v_cmd| <= 1.00e-04 V, |vel_est| <= 1.00e-04 rad/s, mode and fault_code exact.

| Scenario | Samples | max abs err v_cmd [V] | max abs err vel_est [rad/s] | bit-exact v_cmd samples | mode mismatches | fault_code mismatches | Result |
|---|---|---|---|---|---|---|---|
| disturbance | 1501 | 0 | 0 | 1501 | 0 | 0 | PASS |
| enable | 1201 | 0 | 0 | 1201 | 0 | 0 | PASS |
| limp | 2001 | 0 | 0 | 2001 | 0 | 0 | PASS |
| overcurrent | 1201 | 0 | 0 | 1201 | 0 | 0 | PASS |
| overload | 1501 | 0 | 0 | 1501 | 0 | 0 | PASS |
| overtemp | 801 | 0 | 0 | 801 | 0 | 0 | PASS |
| step | 1501 | 0 | 0 | 1501 | 0 | 0 | PASS |
| undervoltage | 1001 | 0 | 0 | 1001 | 0 | 0 | PASS |

### Generated code metrics (MotorCtrl, Embedded Coder ERT)

| Metric | Value |
|---|---|
| SLOC (MotorCtrl.c + model headers) | 287 |
| Functions | 2 |
| `MotorCtrl_step` NLOC / cyclomatic complexity | 201 / 45 |
| `MotorCtrl_initialize` NLOC / cyclomatic complexity | 17 / 1 |
| Object size, x86-64 host, gcc -O2 (text/data/bss bytes) | 2061 / 0 / 68 |
| Object size, x86-64 host, gcc -Os (text/data/bss bytes) | 1484 / 0 / 68 |
| Stack usage `MotorCtrl_step` (gcc -O2 -fstack-usage) | 112 bytes |
| Stack usage `MotorCtrl_initialize` (gcc -O2 -fstack-usage) | 8 bytes |
| Dynamic memory calls | 0 |
| double / real_T tokens | 0 |
| cppcheck findings (warning/style/performance/portability) | 0 |
| MISRA-style: goto statements / recursive functions / max parameters | 0 / 0 / 0 |
| SIL build compiler warnings (-Wall -Wextra) | 0 |

### Coverage (Simulink Coverage, input vectors of the 8 closed-loop MIL scenarios)

| Scope | Decision | Condition | MC/DC |
|---|---|---|---|
| MotorCtrl (whole model) | 59/63 (93.7 %) | 52/60 (86.7 %) | 15/24 (62.5 %) |
| Supervisor chart | 37/41 (90.2 %) | 34/42 (81 %) | 13/21 (61.9 %) |

### Model Advisor (Simulink Check)

98 checks (mathworks.hism.* (high-integrity modeling) + mathworks.codegen.CodeGenSanity): 92 passed, 4 warnings, 2 informational, 0 failed, 0 not run. Per-check status is in `results/model_advisor.json`.

### Requirements traceability

| Requirement | Title | Method | Verified by | Status |
|---|---|---|---|---|
| REQ-001 | Position step response | MIL test | positionStepResponse | PASS |
| REQ-002 | Steady-state accuracy | MIL test | positionStepResponse | PASS |
| REQ-003 | Load disturbance rejection | MIL test | loadDisturbanceRejection | PASS |
| REQ-004 | Voltage limits | MIL test | voltageLimitsOpenLoopOverhauling, limpModeLimitsAndRecovery, currentAndVoltageLimitsDuringStep | PASS |
| REQ-005 | Current limiting | MIL test | currentAndVoltageLimitsDuringStep | PASS |
| REQ-006 | Initialisation | MIL test | initDwellAndOutputsZero | PASS |
| REQ-007 | Enable / disable | MIL test | enableDisableTiming | PASS |
| REQ-008 | Overcurrent protection | MIL test | overcurrentGlitchDoesNotTrip, overcurrentTrips | PASS |
| REQ-009 | Undervoltage protection | MIL test | undervoltageTrip | PASS |
| REQ-010 | Thermal derating (LIMP) | MIL test | limpModeLimitsAndRecovery | PASS |
| REQ-011 | Over-temperature trip | MIL test | overtemperatureTrip | PASS |
| REQ-012 | Tracking-error fault | MIL test | trackingErrorFault | PASS |
| REQ-013 | Fault latch and reset | MIL test | faultLatchAndReset | PASS |
| REQ-014 | Code generation | Code inspection (script) | tools/code_metrics.py + results/codegen.json | PASS |
| REQ-015 | MIL/SIL equivalence | SIL back-to-back | sil/run_sil.sh + tools/b2b_compare.py | PASS |
<!-- RESULTS:END -->

## Running it

MATLAB steps run locally only (they need licensed MathWorks products); CI runs
`ruff`, `tools/make_report.py --check` and `pytest` on the committed results.

```bash
# 1. MATLAB R2026b (Windows or Linux), from the repository root
matlab -batch "addpath('scripts'); run_all"

# 2. Linux / WSL: compile generated code, run SIL, compare, metrics
python3 -m venv .venv && .venv/bin/pip install lizard==1.17.13 pytest
PY=.venv/bin/python bash sil/run_sil.sh

# 3. tables + checks
python3 tools/make_report.py
pytest -q tests_py
```

Required products: Simulink, Stateflow, Embedded Coder (with Simulink Coder),
Simulink Test, Simulink Coverage, Simulink Check; Simulink Design Verifier is
used by four of the Model Advisor checks (divide-by-zero, dead code, square
root, reciprocal square root). gcc, cppcheck and lizard for the host-side SIL
build and metrics.

## Environment

Recorded by `scripts/record_environment.m` and `sil/run_sil.sh`:

- MATLAB R2026b with Simulink, Stateflow, Embedded Coder, Simulink Coder,
  Simulink Test, Simulink Check, Simulink Coverage, Simulink Design Verifier
  (installed and `license('test')` true; see `results/environment_matlab.json`).
  Polyspace is not installed, so no Polyspace analysis was run.
- SIL host: x86-64 Linux (Ubuntu 24.04 under WSL2), gcc; see
  `results/sil_toolchain.json`.

## Scope and limitations

- MIL and SIL run on the host PC. No processor-in-the-loop, no embedded target
  and no motor hardware are involved; the object sizes reported are for the
  x86-64 host build.
- In the closed-loop scenarios the back-EMF current clamp keeps |v_cmd| well
  below the 22 V (RUN) / 12 V (LIMP) / 0.95 x vbus limits, so those limits only
  become the active constraint in `voltageLimitsOpenLoopOverhauling`, which
  drives the standalone controller open loop with an overhauling motion
  (position ramp at +60 rad/s).
- The back-to-back check covers the input vectors of the 8 closed-loop
  scenarios only; it shows the generated code reproduces the model on those
  vectors, not on every reachable input.
- The plant is a lumped-parameter model with representative numbers for a
  small 24 V brushed servo motor, not identified from a specific motor.
- The "MISRA-style" numbers are complexity and structure metrics (lizard,
  scans for goto/recursion/dynamic memory) plus cppcheck's general checks.
  No MISRA C compliance analysis was performed.
- Model Advisor runs the high-integrity (`mathworks.hism.*`) check group plus the
  code-generation-objectives check; remaining warnings are listed per check in
  `results/model_advisor.json`.
- Requirements are kept in a CSV file and linked to tests via test tags, not in
  Requirements Toolbox.

## Repository layout

```
params/          controller calibration and plant parameters (.m)
model_build/     builders for MotorCtrl (incl. Stateflow chart) and MotorSys
scenarios/       MIL stimulus definitions and the scenario runner
tests/           Simulink Test MIL test class + metric recorder
scripts/         pipeline steps (MATLAB)
sil/             host SIL harness (C) and build/run script
tools/           back-to-back compare, code metrics, report generation (Python)
requirements/    requirements table (CSV)
results/         committed result files (JSON/Markdown)
tests_py/        pytest checks on the committed results
```

## License

MIT, see [LICENSE](LICENSE).
