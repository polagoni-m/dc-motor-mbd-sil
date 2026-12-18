#!/usr/bin/env bash
# Compile the Embedded Coder generated MotorCtrl code with the SIL harness on the
# host PC (x86-64 Linux, gcc), replay every MIL input vector, then compare the
# outputs back-to-back and compute code metrics.
#
# Prerequisite: MATLAB steps in scripts/run_all.m (build/codegen and build/b2b).
# Usage: bash sil/run_sil.sh            (PY=<python with lizard> to override)
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
PY="${PY:-python3}"
CODE="$ROOT/build/codegen/MotorCtrl_ert_rtw"
OUT="$ROOT/build/sil"
mkdir -p "$OUT"

CFLAGS="-std=c99 -O2 -ffp-contract=off -Wall -Wextra"
echo "== compile generated code + harness ($CFLAGS)"
gcc $CFLAGS -I"$CODE" "$CODE/MotorCtrl.c" "$ROOT/sil/sil_harness.c" \
    -o "$OUT/sil_harness" -lm 2> "$OUT/compile_warnings.txt" || { cat "$OUT/compile_warnings.txt"; exit 1; }
WARN=$(grep -c 'warning:' "$OUT/compile_warnings.txt" || true)
echo "compiler warnings: $WARN"

echo "== run SIL for each scenario"
for f in "$ROOT"/build/b2b/*_in.csv; do
    sc=$(basename "$f" _in.csv)
    "$OUT/sil_harness" "$f" "$ROOT/build/b2b/${sc}_sil_out.csv"
done

GCCV=$(gcc --version | head -1)
"$PY" - "$ROOT/results/sil_toolchain.json" "$GCCV" "$CFLAGS" "$WARN" <<'EOF'
import json, sys, platform
out, gccv, flags, warn = sys.argv[1:5]
json.dump({
    "host": "x86-64 Linux (Ubuntu 24.04 under WSL2 on the Windows PC)",
    "compiler": gccv,
    "cflags": flags,
    "compiler_warnings": int(warn),
    "harness": "sil/sil_harness.c drives MotorCtrl_initialize/MotorCtrl_step",
}, open(out, "w"), indent=2)
EOF

echo "== back-to-back compare"
"$PY" "$ROOT/tools/b2b_compare.py" "$ROOT"
echo "== code metrics"
"$PY" "$ROOT/tools/code_metrics.py" "$ROOT"
