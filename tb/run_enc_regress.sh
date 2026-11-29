#!/usr/bin/env bash
# Encoder RTL regression: Verilator -Wall lint for several configurations, then
# the clocked testbench across bus widths, FIFO depths, DEBUG on/off and stall
# patterns. Usage: tb/run_enc_regress.sh <vector dir>
set -euo pipefail
dir=$(cd "${1:?usage: $0 <vector dir>}" && pwd)
here=$(cd "$(dirname "$0")" && pwd)
rtl="$here/../rtl"
files=("$rtl/lint.vlt" "$dir/qc_code_pkg.sv" "$rtl/common/qcldpc_dbg_cnt.sv" "$rtl/common/qcldpc_sync_fifo.sv"
       "$rtl/enc/qcldpc_enc_core.sv" "$rtl/enc/qcldpc_enc_top.sv")
for g in "" "-GDEBUG=1'b0 -GDATA_W=32" "-GDATA_W=8" "-GDATA_W=128 -GFIFO_DEPTH=4"; do
  # shellcheck disable=SC2086
  verilator --lint-only -Wall $g --top-module qcldpc_enc_top "${files[@]}"
  echo "lint ok [${g:-default}]"
done
fail=0
run() {
  if out=$("$here/run_enc.sh" "$dir" "$@" 2>&1) && grep -q '^PASS' <<<"$out"; then
    echo "PASS [$*] $(grep -o 'DBG_LAST_FRAME_CYCLES *[0-9]*' <<<"$out" || true)"
  else
    echo "FAIL [$*]"; echo "$out" | tail -20; fail=1
  fi
}
run 64 1 32 -- +seed=1
run 64 1 32 -- +seed=2 +in_gap=0 +out_stall=0
run 64 1 32 -- +seed=3 +in_gap=80 +out_stall=80
run 8 1 32 -- +seed=4
run 16 1 8 -- +seed=5
run 32 0 32 -- +seed=6
run 128 1 4 -- +seed=7 +in_gap=0 +out_stall=0
run 128 1 4 -- +seed=8 +in_gap=50 +out_stall=50
exit $fail
