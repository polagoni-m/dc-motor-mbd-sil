# Design notes

## What it does

This repository builds a model-based design workflow for a DC motor position servo entirely from MATLAB scripts: a
Simulink plant model, a discrete single-precision controller in a separate referenced model, and a Stateflow
supervisor. The controller is verified with requirement-tagged Simulink Test MIL tests, Embedded Coder generates C code,
and that code is checked sample by sample against the model in two host-PC SIL setups
(Simulink SIL simulation mode on Windows and a gcc replay on Linux/WSL2). Everything is simulation: the motor is a
lumped-parameter model with representative parameters, not identified from a specific motor, and there is no
target board, no PIL run and no physical motor.

## How it works

```mermaid
flowchart LR
    P[params/*.m<br/>plant + controller constants] --> B[model_build/<br/>build_motorctrl.m<br/>build_supervisor.m<br/>build_motorsys.m]
    B --> MS[MotorSys.slx<br/>plant + referenced MotorCtrl<br/>ode4 @ 0.1 ms]
    S[scenarios/<br/>scenario_catalog.m] --> MS
    MS --> T[tests/MotorCtrlMILTest.m<br/>MIL tests]
    T --> R1[results/mil_results.json]
    MS --> V[scripts/run_b2b_mil.m<br/>logged controller inputs<br/>+ open-loop MIL outputs]
    V --> COV[scripts/run_coverage.m]
    V --> SM[scripts/run_sil_mode_b2b.m<br/>Simulink SIL mode, MinGW-w64]
    B --> CG[scripts/run_codegen.m<br/>Embedded Coder ERT]
    CG --> GR[sil/run_sil.sh + sil/sil_harness.c<br/>gcc replay]
    V --> GR
    GR --> CMP[tools/b2b_compare.py<br/>tools/code_metrics.py]
    B --> MA[scripts/run_model_advisor.m]
    SM --> REP[tools/make_report.py]
    CMP --> REP
    COV --> REP
    MA --> REP
    R1 --> REP
    REP --> OUT[results/summary.md<br/>results/traceability.md<br/>README tables]
```

Stages:

1. **Parameters.** [`params/plant_params.m`](../params/plant_params.m) holds the motor, gearbox, encoder and thermal
   constants; [`params/ctrl_params.m`](../params/ctrl_params.m) holds the controller gains, limits and supervisor
   thresholds. Controller values are inlined into the generated code.
2. **Model construction.** [`model_build/build_motorctrl.m`](../model_build/build_motorctrl.m) adds every block and
   line of the controller programmatically; [`model_build/build_supervisor.m`](../model_build/build_supervisor.m)
   writes the Stateflow chart; [`model_build/build_motorsys.m`](../model_build/build_motorsys.m) builds the plant and
   references `MotorCtrl` through a Model block, with a zero-order hold and type cast on every controller input.
   [`model_build/apply_hism_settings.m`](../model_build/apply_hism_settings.m) applies the high-integrity settings.
3. **Scenarios and MIL tests.** [`scenarios/scenario_catalog.m`](../scenarios/scenario_catalog.m) defines the
   stimuli; [`tests/MotorCtrlMILTest.m`](../tests/MotorCtrlMILTest.m) is an `sltest.TestCase` class whose tests are
   tagged with requirement IDs from [`requirements/requirements.csv`](../requirements/requirements.csv), run by
   [`scripts/run_mil_tests.m`](../scripts/run_mil_tests.m).
4. **Back-to-back vectors.** [`scripts/run_b2b_mil.m`](../scripts/run_b2b_mil.m) logs the controller inputs at
   1 kHz during closed-loop MIL, re-simulates the standalone `MotorCtrl` open loop with them and checks that the
   referenced-model outputs match the standalone model.
5. **Coverage and Model Advisor.** [`scripts/run_coverage.m`](../scripts/run_coverage.m) and
   [`scripts/run_model_advisor.m`](../scripts/run_model_advisor.m).
6. **SIL check 1.** [`scripts/run_sil_mode_b2b.m`](../scripts/run_sil_mode_b2b.m) simulates `MotorCtrl` in normal
   and in software-in-the-loop mode with the same input Dataset and compares the outputs.
7. **SIL check 2.** [`scripts/run_codegen.m`](../scripts/run_codegen.m) generates ERT code;
   [`sil/run_sil.sh`](../sil/run_sil.sh) compiles it with [`sil/sil_harness.c`](../sil/sil_harness.c), replays the
   same vectors, and calls [`tools/b2b_compare.py`](../tools/b2b_compare.py) and
   [`tools/code_metrics.py`](../tools/code_metrics.py).
8. **Report.** [`tools/make_report.py`](../tools/make_report.py) renders the tables from `results/`;
   [`tests_py/test_results.py`](../tests_py/test_results.py) checks in CI that they match the files.

## Key equations

Symbols: $i$ armature current, $\omega_m$ and $\theta_m$ motor-shaft speed and angle, $v_a$ applied voltage,
$\tau_L$ load torque, $N$ gear ratio, $T$ winding temperature, $T_s$ controller sample time.

**Armature circuit** ([`build_motorsys.m`](../model_build/build_motorsys.m), blocks `v_sum`, `inv_L`, `i_int`),
with $v_a$ the controller command saturated to $\pm v_{bus}$ (block `v_app`):

$$L_a \frac{di}{dt} = v_a - R_a i - K_E\,\omega_m$$

**Rigid shaft with viscous friction and gearbox** (blocks `t_sum`, `inv_J`, `w_int`, `th_int`, `to_load`):

$$J_m \frac{d\omega_m}{dt} = K_T i - B_m \omega_m - \frac{\tau_L}{N}, \qquad \theta_{load} = \frac{\theta_m}{N}$$

**Winding thermal model** (blocks `i_sq`, `Ri2`, `dT`, `inv_Rth`, `p_net`, `T_int`), $R_{th}$ in K/W and $C_{th}$
in J/K:

$$C_{th} \frac{dT}{dt} = R_a i^2 - \frac{T - T_{amb}}{R_{th}}$$

**Encoder quantisation** (blocks `enc_q`, `enc_load`), with $q_{\Delta}(\cdot)$ rounding to a multiple of $\Delta$ and
$C$ the counts per motor revolution:

$$\theta_{meas} = \frac{1}{N}\, q_{2\pi/C}(\theta_m)$$

**Velocity estimate**: backward difference plus first-order IIR low-pass
([`build_motorctrl.m`](../model_build/build_motorctrl.m), blocks `dpos`, `inv_Ts`, `lpf_a`, `lpf_sum`), $a$ =
`VEL_FILT_A`:

$$\hat\omega_k = \hat\omega_{k-1} + a\left(\frac{\theta_k - \theta_{k-1}}{T_s} - \hat\omega_{k-1}\right)$$

**Cascade control law** (blocks `Kp_pos`, `vel_ref_sat`, `Kp_vel`, `Ki_vel`, `vel_int`, a forward-Euler
discrete-time integrator that is reset while the output is disabled):

$$\omega_{ref} = \mathrm{sat}_{\pm\omega_{lim}}\big(K_{p,pos}(\theta_{cmd} - \theta_{meas})\big), \quad
e_\omega = \omega_{ref} - \hat\omega, \quad u = K_{p,vel}\, e_\omega + I_k, \quad I_{k+1} = I_k + T_s K_{i,vel}\, e_\omega\, g_k$$

**Voltage limits with back-EMF current clamp** (blocks `v_lim_eff`, `emf_hat`, `r_ilim`, `v_upper`, `v_lower0`,
`v_lower`, `v_sat`). $V_{lim}$ comes from the supervisor and $\hat K_E$, $\hat R$ are the controller's estimates:

$$V = \min(V_{lim},\ 0.95\, v_{bus}), \quad
u_{hi} = \min\big(V,\ \hat K_E N \hat\omega + \hat R I_{LIM}\big), \quad
u_{lo} = \min\big(\max(-V,\ \hat K_E N \hat\omega - \hat R I_{LIM}),\ u_{hi}\big)$$

Because $v - \hat K_E N\hat\omega \approx R i$ at low inductance, keeping $v$ inside $\hat K_E N \hat\omega \pm \hat R
I_{LIM}$ bounds the current to roughly $\pm I_{LIM}$ without a current loop.

**Clamping anti-windup** (blocks `above_up`, `below_lo`, `is_sat`, `e_x_u`, `same_sign`, `clamp`, `aw_gate`): the
integrator input gate $g_k$ is 0 when the output saturates and the error pushes further into saturation:

$$g_k = \neg\Big[(u > u_{hi} \ \lor\ u < u_{lo}) \ \land\ e_\omega\, u > 0\Big]$$

## Design choices

- **Models built from `.m` scripts rather than committed `.slx` files**, because the scripts diff and review like
  code, and the binary model (with its metadata) never enters the history.
- **Controller as a referenced model rather than a subsystem of the plant model**, so the same `MotorCtrl` is used
  unchanged in closed-loop MIL, standalone open-loop MIL, coverage, code generation and SIL mode.
- **Back-EMF voltage clamp rather than an inner current loop**, because a 1 kHz controller with a 1 mH / 1 ohm
  armature would need a much faster current loop; the clamp limits current using the estimated back-EMF and needs
  no current feedback in the control path (the measured current is used only for overcurrent protection).
- **Single precision with inlined parameters**, which keeps the generated step function free of `double` and of
  parameter structures (0 `double` tokens in [`results/code_metrics.json`](../results/code_metrics.json)).
- **Clamping anti-windup detected with ordered comparisons** (`>` / `<`) rather than by testing the saturation
  output for equality, which follows the no-float-equality modelling guideline noted in the builder.
- **Two independent SIL checks rather than one.** SIL mode exercises the MathWorks SIL flow; the gcc replay uses a
  separate compiler, separate OS and a hand-written harness, and is also the build the code metrics come from.
  `-ffp-contract=off` stops gcc from fusing multiply-adds, which would change single-precision rounding.
- **Back-to-back driven by logged closed-loop inputs rather than synthetic vectors**, so the compared trajectories
  are the ones the controller actually sees in the MIL scenarios.
- **Debounced faults in Stateflow with latched fault bits and a reset handshake**, so short glitches (a 3 ms
  overcurrent, a 5 ms undervoltage dip) do not trip, and a fault cannot be cleared while enable is still high.

## Limits and assumptions

- Simulation only: MIL and both SIL checks run on an x86-64 host PC. There is no processor-in-the-loop run, no
  embedded target and no motor. Object sizes and SIL execution times are for the host, not for a microcontroller.
- SIL execution-time profiling is on a non-real-time Windows host with a 100 ns timer; most steps are below one
  tick, so the numbers are an order of magnitude only.
- The plant is a lumped model: rigid shaft, viscous friction only (no Coulomb friction, backlash or gear
  efficiency), constant resistance (no temperature coefficient), a first-order thermal model and an ideal
  quantised encoder.
- Back-to-back equivalence is shown on the input vectors of the 8 closed-loop scenarios, not on every reachable
  input.
- In closed loop the current clamp keeps `v_cmd` well below the RUN/LIMP/bus voltage limits, so those limits are
  exercised only by the open-loop overhauling test.
- MC/DC coverage is 62.5 % (15/24) for the whole model: the 8 scenarios do not exercise every condition outcome.
- "MISRA-style" figures are structure and complexity metrics plus cppcheck general checks, not a MISRA compliance
  analysis. Requirements live in a CSV file, not in Requirements Toolbox.

## Where the numbers come from

All tables in the README are rendered by [`tools/make_report.py`](../tools/make_report.py) from the files below.

| Headline result | Producing script | Output file |
|---|---|---|
| 13/13 MIL tests passed (8 closed-loop scenarios + 1 open-loop test) | [`scripts/run_mil_tests.m`](../scripts/run_mil_tests.m) | [`results/mil_results.json`](../results/mil_results.json) |
| Step response: 0 % overshoot, 0.2853 s 2 % settling | [`tests/MotorCtrlMILTest.m`](../tests/MotorCtrlMILTest.m) | [`results/mil_results.json`](../results/mil_results.json) |
| 15/15 requirements verified | [`tools/make_report.py`](../tools/make_report.py) | [`results/traceability.md`](../results/traceability.md) |
| Closed-loop referenced model vs standalone model: max difference 0 | [`scripts/run_b2b_mil.m`](../scripts/run_b2b_mil.m) | [`results/mil_openloop_consistency.json`](../results/mil_openloop_consistency.json) |
| MIL vs Simulink SIL mode: 10708 samples, max error 0, 0 mode/fault mismatches | [`scripts/run_sil_mode_b2b.m`](../scripts/run_sil_mode_b2b.m) | [`results/sil_mode_b2b.json`](../results/sil_mode_b2b.json) |
| MIL vs gcc replay: 10708 samples, max error 0, 0 mode/fault mismatches | [`sil/run_sil.sh`](../sil/run_sil.sh), [`tools/b2b_compare.py`](../tools/b2b_compare.py) | [`results/b2b_results.json`](../results/b2b_results.json) |
| Generated code: 287 SLOC, `MotorCtrl_step` cyclomatic complexity 45, .text 2061 B (-O2) / 1484 B (-Os) | [`tools/code_metrics.py`](../tools/code_metrics.py) | [`results/code_metrics.json`](../results/code_metrics.json) |
| Coverage: decision 93.7 %, condition 86.7 %, MC/DC 62.5 % | [`scripts/run_coverage.m`](../scripts/run_coverage.m) | [`results/coverage.json`](../results/coverage.json) |
| Model Advisor: 98 checks, 92 passed, 4 warnings, 0 failed | [`scripts/run_model_advisor.m`](../scripts/run_model_advisor.m) | [`results/model_advisor.json`](../results/model_advisor.json) |
| Compiler and toolchain versions | [`scripts/run_sil_mode_b2b.m`](../scripts/run_sil_mode_b2b.m), [`sil/run_sil.sh`](../sil/run_sil.sh) | [`results/sil_mode_b2b.json`](../results/sil_mode_b2b.json), [`results/sil_toolchain.json`](../results/sil_toolchain.json) |
| Aggregate figures | [`tools/make_report.py`](../tools/make_report.py) | [`results/summary.json`](../results/summary.json), [`results/summary.md`](../results/summary.md) |
