# Requirements traceability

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
| REQ-015 | MIL/SIL equivalence | SIL back-to-back | scripts/run_sil_mode_b2b.m (Simulink SIL mode) + sil/run_sil.sh, tools/b2b_compare.py (gcc replay) | PASS |
