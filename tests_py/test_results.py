"""Consistency checks on the committed result files (no MATLAB needed).

* README result tables and results/summary.* are exactly what
  tools/make_report.py renders from the JSON result files
* every requirement is linked to at least one test or check, and every test
  tag names a real requirement
* per-metric pass flags agree with value/op/limit, and a test passes only if
  all its metrics pass
* aggregate numbers (MIL totals, back-to-back maxima, coverage percentages,
  code-metric maxima) agree with their per-item data
"""
import csv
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
