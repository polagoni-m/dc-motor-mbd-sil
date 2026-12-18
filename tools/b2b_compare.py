#!/usr/bin/env python3
"""Back-to-back comparison: MIL (standalone MotorCtrl, normal mode) vs SIL
(Embedded Coder generated C compiled with gcc on the host PC).

Reads build/b2b/<scenario>_mil_out.csv and <scenario>_sil_out.csv and writes
results/b2b_results.json. Continuous outputs must agree within an absolute
tolerance; integer outputs (mode, fault_code) must match exactly.
"""
import csv
import json
import sys
from pathlib import Path

TOL = {"v_cmd": 1e-4, "vel_est": 1e-4}   # absolute tolerance [V], [rad/s]
EXACT = ("mode", "fault_code")


def read(path):
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    return rows


def compare(mil, sil):
    if len(mil) != len(sil):
        raise SystemExit(f"length mismatch {len(mil)} vs {len(sil)}")
    res = {"samples": len(mil)}
    for key in TOL:
        errs = [abs(float(a[key]) - float(b[key])) for a, b in zip(mil, sil)]
        res[f"max_abs_err_{key}"] = max(errs)
        res[f"bit_exact_samples_{key}"] = sum(1 for e in errs if e == 0.0)
    for key in EXACT:
        res[f"mismatches_{key}"] = sum(1 for a, b in zip(mil, sil) if int(a[key]) != int(b[key]))
    res["pass"] = all(res[f"max_abs_err_{k}"] <= t for k, t in TOL.items()) and all(
        res[f"mismatches_{k}"] == 0 for k in EXACT)
    return res


def main(root):
    root = Path(root)
    b2b = root / "build" / "b2b"
    scenarios = sorted(p.name[: -len("_mil_out.csv")] for p in b2b.glob("*_mil_out.csv"))
    if not scenarios:
        raise SystemExit("no MIL outputs found; run scripts/run_all.m first")
    per = {}
    for sc in scenarios:
        per[sc] = compare(read(b2b / f"{sc}_mil_out.csv"), read(b2b / f"{sc}_sil_out.csv"))
    overall = {
        "scenarios": len(per),
        "total_samples": sum(r["samples"] for r in per.values()),
        "max_abs_err_v_cmd": max(r["max_abs_err_v_cmd"] for r in per.values()),
        "max_abs_err_vel_est": max(r["max_abs_err_vel_est"] for r in per.values()),
        "mismatches_mode": sum(r["mismatches_mode"] for r in per.values()),
        "mismatches_fault_code": sum(r["mismatches_fault_code"] for r in per.values()),
        "pass": all(r["pass"] for r in per.values()),
    }
    overall["bit_exact_fraction_v_cmd"] = round(
        sum(r["bit_exact_samples_v_cmd"] for r in per.values()) / overall["total_samples"], 6)
    out = {
        "comparison": "MIL (MotorCtrl normal-mode simulation) vs SIL (generated C, gcc, host PC)",
        "tolerance_abs": TOL,
        "exact_match": list(EXACT),
        "overall": overall,
        "per_scenario": per,
    }
    (root / "results" / "b2b_results.json").write_text(json.dumps(out, indent=2) + "\n")
    print(json.dumps(overall, indent=2))
    return 0 if overall["pass"] else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1] if len(sys.argv) > 1 else "."))
