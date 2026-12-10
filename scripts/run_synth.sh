#!/usr/bin/env bash
# Synthesize window_capture with Yosys (Linux) and check for latches.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
mkdir -p build

yosys -s synth/synth.ys 2>&1 | tee build/synth.log

if grep -qiE 'ERROR' build/synth.log; then
  echo "[FAIL] Yosys reported errors (see build/synth.log)" >&2
  exit 1
fi
if grep -qiE '\$latch|\$_DLATCH' build/synth.log; then
  echo "[FAIL] latch cell present in Yosys log" >&2
  exit 1
fi
if grep -qiE '\$latch|\$_DLATCH' build/window_capture_synth.v; then
  echo "[FAIL] latch cell present in netlist build/window_capture_synth.v" >&2
  exit 1
fi
echo "[PASS] synthesis clean: build/window_capture_synth.v"
