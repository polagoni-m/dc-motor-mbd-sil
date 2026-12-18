#!/usr/bin/env python3
"""Static metrics for the generated MotorCtrl code (host PC, Linux).

* lines / SLOC per generated file
* MISRA-style metrics per function (lizard): NLOC, cyclomatic complexity,
  parameter count; plus goto / recursion scans.
  These are complexity metrics in the spirit of coding-standard reviews,
  not a MISRA C compliance check.
* object size (gcc -O2 and -Os, x86-64 host object, `size`)
* per-function stack usage (gcc -fstack-usage)
* dynamic-memory and double-precision scans
* cppcheck general analysis (warning, style, performance, portability)

Writes results/code_metrics.json.
"""
import json
import re
import subprocess
import sys
import tempfile
from collections import Counter
from pathlib import Path

import lizard

SOURCES = ["MotorCtrl.c"]
HEADER_GLOB = "MotorCtrl*.h"


def sloc(text):
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    text = re.sub(r"//[^\n]*", "", text)
    return sum(1 for ln in text.splitlines() if ln.strip())


def strip_comments(text):
    return re.sub(r"/\*.*?\*/", "", text, flags=re.S)


def run(cmd, **kw):
    return subprocess.run(cmd, capture_output=True, text=True, **kw)


def object_size(code, src, opt, tmp):
    obj = Path(tmp) / f"MotorCtrl{opt}.o"
    r = run(["gcc", "-std=c99", opt, "-ffp-contract=off", "-fstack-usage", "-c",
             f"-I{code}", str(code / src), "-o", str(obj)])
    if r.returncode:
        raise SystemExit(r.stderr)
    out = run(["size", "--format=berkeley", str(obj)]).stdout.splitlines()[1].split()
    text, data, bss = (int(x) for x in out[:3])
    su = Path(str(obj)[:-2] + ".su")
    stack = {}
    for ln in su.read_text().splitlines():
        loc, nbytes, _kind = ln.split("\t")
        stack[loc.split(":")[-1]] = int(nbytes)
    return {"text": text, "data": data, "bss": bss}, stack


def cppcheck(code):
    r = run(["cppcheck", "--enable=warning,style,performance,portability", "--std=c99",
             f"-I{code}", "--template={id}|{severity}|{line}", str(code / "MotorCtrl.c")])
    ids = [ln.split("|")[0] for ln in r.stderr.splitlines() if ln.count("|") == 2]
    ids = [i for i in ids if i not in ("missingIncludeSystem", "checkersReport")]
    return Counter(ids)


def main(root):
    root = Path(root)
    code = root / "build" / "codegen" / "MotorCtrl_ert_rtw"
    headers = sorted(p.name for p in code.glob(HEADER_GLOB))
    files = {}
    for f in SOURCES + headers:
        t = (code / f).read_text()
        files[f] = {"lines": len(t.splitlines()), "sloc": sloc(t)}

    funcs = []
    for f in SOURCES:
        info = lizard.analyze_file(str(code / f))
        for fn in info.function_list:
            funcs.append({"file": f, "name": fn.name, "nloc": fn.nloc,
                          "ccn": fn.cyclomatic_complexity, "params": fn.parameter_count})
    funcs.sort(key=lambda d: -d["ccn"])

    with tempfile.TemporaryDirectory() as tmp:
        size_o2, stack_o2 = object_size(code, "MotorCtrl.c", "-O2", tmp)
        size_os, _ = object_size(code, "MotorCtrl.c", "-Os", tmp)

    src = strip_comments("\n".join((code / f).read_text() for f in SOURCES + headers))
    dyn = len(re.findall(r"\b(malloc|calloc|realloc|free)\s*\(", src))
    dbl = len(re.findall(r"\b(double|real_T|real64_T)\b", src))
    gotos = len(re.findall(r"\bgoto\b", src))
    names = [f["name"] for f in funcs]
    recursion = []
    for f in SOURCES:
        for fn in lizard.analyze_file(str(code / f)).function_list:
            body = "\n".join((code / f).read_text().splitlines()[fn.start_line:fn.end_line])
            if re.search(rf"\b{re.escape(fn.name)}\s*\(", body):
                recursion.append(fn.name)

    general = cppcheck(code)

    out = {
        "scope": "Embedded Coder output for MotorCtrl (MotorCtrl.c + MotorCtrl*.h); "
                 "shared rtwtypes.h excluded",
        "files": files,
        "total_sloc": sum(v["sloc"] for v in files.values()),
        "functions": funcs,
        "function_count": len(funcs),
        "max_ccn": max(f["ccn"] for f in funcs),
        "max_nloc": max(f["nloc"] for f in funcs),
        "misra_style": {
            "goto_statements": gotos,
            "recursive_functions": recursion,
            "max_params": max(f["params"] for f in funcs),
            "functions_over_ccn_20": [n for n, f in zip(names, funcs) if f["ccn"] > 20],
        },
        "object_size_bytes_x86_64_host": {"gcc -O2": size_o2, "gcc -Os": size_os},
        "stack_usage_bytes_gcc_O2": stack_o2,
        "dynamic_memory_calls": dyn,
        "double_precision_tokens": dbl,
        "cppcheck_general_findings": dict(general),
        "tools": {
            "lizard": lizard.version,
            "cppcheck": run(["cppcheck", "--version"]).stdout.strip(),
            "gcc": run(["gcc", "--version"]).stdout.splitlines()[0],
        },
        "note": "Object sizes are for the x86-64 host build used for SIL, not for an "
                "embedded target. 'MISRA-style' metrics are complexity/structure "
                "indicators only; no MISRA C compliance analysis was performed.",
    }
    (root / "results" / "code_metrics.json").write_text(json.dumps(out, indent=2) + "\n")
    print(json.dumps({k: out[k] for k in ("total_sloc", "function_count", "max_ccn",
                                           "misra_style", "object_size_bytes_x86_64_host",
                                           "cppcheck_general_findings")}, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1] if len(sys.argv) > 1 else "."))
