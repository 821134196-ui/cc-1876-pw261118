#!/usr/bin/env bash
# Build and run the self-checking simulation with Icarus Verilog (Linux).
# Usage: scripts/run_sim.sh [+vcd]
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
mkdir -p build

iverilog -g2012 -Wall \
  -o build/sim.vvp \
  rtl/window_capture.v \
  tb/tb_window_capture.v

if [[ "${1:-}" == "+vcd" ]]; then
  vvp build/sim.vvp +vcd 2>&1 | tee build/sim.log
else
  vvp build/sim.vvp 2>&1 | tee build/sim.log
fi

grep -q "ALL SELF-CHECK TESTS PASSED" build/sim.log
echo "[PASS] simulation verified (build/sim.log)"
