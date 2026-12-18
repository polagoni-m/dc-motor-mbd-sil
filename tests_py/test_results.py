"""Consistency checks on the committed result files (no MATLAB needed).

* README result tables and results/summary.* are exactly what
  tools/make_report.py renders from the JSON result files
* every requirement is linked to at least one test or check, and every test
  tag names a real requirement
* per-metric pass flags agree with value/op/limit, and a test passes only if
  all its metrics pass
* aggregate numbers (MIL totals, back-to-back maxima, coverage percentages,
  code-metric maxima) agree with their per-item data
* the Simulink SIL-mode back-to-back result file exists, is unchanged (pinned
  SHA-256), uses the same scenarios and sample counts as the gcc replay, and its
  numbers appear in the README
"""
import csv
import hashlib
import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import make_report  # noqa: E402

RES = ROOT / "results"


def j(name):
    return json.loads((RES / name).read_text())


def as_list(x):
    return x if isinstance(x, list) else [x]


@pytest.fixture(scope="module")
def data():
    return make_report.load_all()


def test_readme_and_summaries_are_up_to_date():
    assert make_report.main(check=True) == 0, "run: python3 tools/make_report.py"


def test_readme_block_matches_render(data):
    readme = (ROOT / "README.md").read_text(encoding="utf-8")
    assert make_report.render_block(data) in readme


def test_requirements_are_all_traced(data):
    with open(ROOT / "requirements" / "requirements.csv", newline="") as f:
        req_ids = [r["id"] for r in csv.DictReader(f)]
    assert len(req_ids) == len(set(req_ids))
    rows = make_report.trace_rows(data)
    assert [r[0] for r in rows] == req_ids
    assert all(r[4] != "NOT COVERED" for r in rows)
    tags = {t for test in as_list(data["mil"]["tests"]) for t in as_list(test["requirements"])}
    assert tags <= set(req_ids)


@pytest.mark.parametrize("op,fn", [("<=", lambda v, lim: v <= lim), (">=", lambda v, lim: v >= lim),
                                   ("==", lambda v, lim: v == lim)])
def test_metric_pass_flags_consistent(data, op, fn):
    for t in as_list(data["mil"]["tests"]):
        for m in as_list(t["metrics"]):
            if m["op"] == op:
                assert m["pass"] == fn(m["value"], m["limit"]), (t["name"], m["name"])


def test_test_pass_equals_all_metrics_pass(data):
    for t in as_list(data["mil"]["tests"]):
        ms = as_list(t["metrics"])
        assert ms, t["name"]
        assert t["passed"] == all(m["pass"] for m in ms), t["name"]


def test_mil_totals(data):
    mil = data["mil"]
    tests = as_list(mil["tests"])
    assert mil["total"] == len(tests) == mil["passed"] + mil["failed"]
    assert mil["passed"] == sum(1 for t in tests if t["passed"])


def test_b2b_aggregates(data):
    b = data["b2b"]
    per = b["per_scenario"].values()
    o = b["overall"]
    assert o["scenarios"] == len(b["per_scenario"])
    assert o["total_samples"] == sum(r["samples"] for r in per)
    assert o["max_abs_err_v_cmd"] == max(r["max_abs_err_v_cmd"] for r in per)
    assert o["max_abs_err_vel_est"] == max(r["max_abs_err_vel_est"] for r in per)
    for r in per:
        assert r["pass"] == (r["max_abs_err_v_cmd"] <= b["tolerance_abs"]["v_cmd"]
                             and r["max_abs_err_vel_est"] <= b["tolerance_abs"]["vel_est"]
                             and r["mismatches_mode"] == 0 and r["mismatches_fault_code"] == 0)
        assert 0 <= r["bit_exact_samples_v_cmd"] <= r["samples"]
    assert o["pass"] == all(r["pass"] for r in per)


def test_b2b_covers_every_mil_scenario(data):
    assert sorted(data["b2b"]["per_scenario"]) == sorted(as_list(data["mil"]["scenarios"]))
    ol = {s["scenario"]: s for s in as_list(data["ol"]["scenarios"])}
    assert sorted(ol) == sorted(data["b2b"]["per_scenario"])
    for sc, r in data["b2b"]["per_scenario"].items():
        assert ol[sc]["samples"] == r["samples"]


def test_coverage_percentages(data):
    for scope in ("model", "supervisor_chart"):
        for metric in ("decision", "condition", "mcdc"):
            c = data["cov"][scope][metric]
            assert 0 < c["covered"] <= c["total"]
            assert c["percent"] == pytest.approx(round(100 * c["covered"] / c["total"], 1))


def test_code_metrics_consistent(data):
    cm = data["cm"]
    funcs = as_list(cm["functions"])
    assert cm["function_count"] == len(funcs)
    assert cm["max_ccn"] == max(f["ccn"] for f in funcs)
    assert cm["max_nloc"] == max(f["nloc"] for f in funcs)
    assert cm["total_sloc"] == sum(f["sloc"] for f in cm["files"].values())
    assert cm["dynamic_memory_calls"] == 0
    assert cm["double_precision_tokens"] == 0
    assert set(data["cg"]["entry_points"]) <= {f["name"] for f in funcs}


def test_model_advisor_counts(data):
    ma = data["ma"]
    checks = as_list(ma["checks"])
    assert ma["num_checks"] == len(checks)
    assert ma["num_pass"] + ma["num_warn"] + ma["num_fail"] + ma["num_not_run"] <= ma["num_checks"]
    assert ma["num_pass"] == sum(1 for c in checks if c["status"] == "Passed")
    assert ma["num_warn"] == sum(1 for c in checks if c["status"] == "Warning")
    n_info = sum(1 for c in checks if c["status"] == "Information")
    assert ma["num_pass"] + ma["num_warn"] + ma["num_fail"] + ma["num_not_run"] + n_info == ma["num_checks"]


def test_environment_products_licensed(data):
    env = data["env"]
    installed = {p["product"] for p in as_list(env["installed_products"])}
    for prod in ("Simulink", "Stateflow", "Embedded Coder", "Simulink Test"):
        assert prod in installed
    lic = env["license_test"]
    assert lic["Stateflow"] and lic["RTW_Embedded_Coder"] and lic["Simulink_Test"]


# SHA-256 of results/sil_mode_b2b.json (LF line endings) as produced by
# scripts/run_sil_mode_b2b.m. Update deliberately after re-running the SIL step.
SIL_MODE_SHA256 = "20868137e1465fe2406ab645d4c6562b592a5acc99c8b8303b8df239e000465c"


def test_sil_mode_result_file_present_and_unchanged():
    f = RES / "sil_mode_b2b.json"
    assert f.is_file(), "results/sil_mode_b2b.json missing: run scripts/run_sil_mode_b2b.m"
    digest = hashlib.sha256(f.read_bytes().replace(b"\r\n", b"\n")).hexdigest()
    assert digest == SIL_MODE_SHA256, "results/sil_mode_b2b.json changed; re-check and re-pin"


def test_sil_mode_aggregates(data):
    b = data["silm"]
    per = b["per_scenario"].values()
    o = b["overall"]
    assert o["scenarios"] == len(b["per_scenario"])
    assert o["total_samples"] == sum(r["samples"] for r in per)
    assert o["max_abs_err_v_cmd"] == max(r["max_abs_err_v_cmd"] for r in per)
    assert o["max_abs_err_vel_est"] == max(r["max_abs_err_vel_est"] for r in per)
    assert o["mismatches_mode"] == sum(r["mismatches_mode"] for r in per)
    assert o["mismatches_fault_code"] == sum(r["mismatches_fault_code"] for r in per)
    assert o["bit_exact_samples_v_cmd"] == sum(r["bit_exact_samples_v_cmd"] for r in per)
    assert o["bit_exact_samples_vel_est"] == sum(r["bit_exact_samples_vel_est"] for r in per)
    tol = b["tolerance_abs"]
    for r in per:
        assert r["pass"] == (r["max_abs_err_v_cmd"] <= tol["v_cmd"] and r["max_abs_err_vel_est"] <= tol["vel_est"]
                             and r["mismatches_mode"] == 0 and r["mismatches_fault_code"] == 0)
    assert o["pass"] == all(r["pass"] for r in per)
    assert o["bit_exact"] == (o["bit_exact_samples_v_cmd"] == o["total_samples"]
                              and o["bit_exact_samples_vel_est"] == o["total_samples"]
                              and o["mismatches_mode"] == 0 and o["mismatches_fault_code"] == 0)
    # same tolerance as the gcc replay comparison
    assert tol == data["b2b"]["tolerance_abs"]


def test_sil_mode_uses_same_vectors_as_gcc_replay(data):
    silm, b2b = data["silm"]["per_scenario"], data["b2b"]["per_scenario"]
    assert sorted(silm) == sorted(b2b) == sorted(as_list(data["mil"]["scenarios"]))
    for sc in silm:
        assert silm[sc]["samples"] == b2b[sc]["samples"], sc
        # normal-mode run in the SIL script reproduces the MIL reference the gcc replay uses
        assert silm[sc]["mil_vs_gcc_replay_reference_max_abs_diff"] == 0, sc
    assert data["silm"]["overall"]["total_samples"] == data["b2b"]["overall"]["total_samples"]


def test_sil_mode_compiler_and_config_recorded(data):
    b = data["silm"]
    assert b["compiler"]["name"] and b["compiler"]["version"]
    assert b["sil_config"]["SystemTargetFile"] == "ert.tlc"
    assert "Windows" in b["sil_config"]["ProdHWDeviceType"]
    assert "Linux" in data["cg"]["config"]["ProdHWDeviceType"]
    text = (RES / "sil_mode_b2b.json").read_text()
    for bad in (":\\\\", "/Users/", "/home/", "AppData"):
        assert bad not in text, bad


def test_sil_mode_profile_is_labelled_host_only(data):
    prof = data["silm"].get("host_execution_profile")
    if prof is None:
        pytest.skip("no profiling data")
    assert "not target" in prof["note"]
    st = prof["step_ns"]
    assert 0 <= st["median"] <= st["p99"] <= st["max"]
    assert prof["step_calls"] == data["silm"]["overall"]["total_samples"]


def test_readme_reports_sil_mode_numbers(data):
    readme = (ROOT / "README.md").read_text(encoding="utf-8")
    s = make_report.summary(data)
    head = (f"**MIL vs Simulink SIL mode** ({s['sil_mode_compiler']}, Windows host): "
            f"{s['sil_mode_samples']} samples, max |error| v_cmd = "
            f"{make_report.fmt(s['sil_mode_max_abs_err_v_cmd'])} V, vel_est = "
            f"{make_report.fmt(s['sil_mode_max_abs_err_vel_est'])} rad/s, mode/fault_code mismatches = "
            f"{s['sil_mode_mode_mismatches']}/{s['sil_mode_fault_code_mismatches']}.")
    assert head in readme
    assert "Back-to-back 1: MIL vs Simulink SIL simulation mode" in readme
    assert "Back-to-back 2: MIL vs generated C replayed with gcc" in readme
    if data["silm"].get("host_execution_profile"):
        assert "below the timer resolution" in readme and "not target-processor timing" in readme
