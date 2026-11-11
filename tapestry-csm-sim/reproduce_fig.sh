#!/bin/sh
# Reproduce the architecture paper's CP-versus-AP partition figure.
#
#   tapestry/tapestry-csm-sim/reproduce_fig.sh [OUTDIR]
#
# Builds the simulated element with T_stale = 1500 ms (the paper's simulation
# setting; the default is 3000 ms), runs the `default` scenario with 10
# elements in AP and CP mode for seeds 1-5, and plots the result.  Needs west
# and the Zephyr SDK, plus pandas and matplotlib.  Takes about six minutes.
set -e

HERE=$(cd "$(dirname "$0")" && pwd)
OUT=$(mkdir -p "${1:-$HERE/build/paper-fig}" && cd "${1:-$HERE/build/paper-fig}" && pwd)
BIN=$HERE/build/element-1500/zephyr/zephyr.exe

west build -b native_sim/native/64 -p always --build-dir "$HERE/build/element-1500" \
    "$HERE/zephyr/element" -- -DEXTRA_CFLAGS=-DWM_STALE_THRESHOLD_MS=1500

cd "$HERE/orchestrator"
for s in 1 2 3 4 5; do
    python3 main.py --elements 10 --scenario default --duration 30 \
        --element-bin "$BIN" --seed "$s" --out "$OUT/ap_$s.csv"
    CONSISTENCY_BIAS=1.0 python3 main.py --elements 10 --scenario default \
        --duration 30 --element-bin "$BIN" --seed "$s" --out "$OUT/cp_$s.csv"
done

python3 plot_paper.py "$OUT" "$OUT/ap_vs_cp_10.png"
echo "figure: $OUT/ap_vs_cp_10.png"
