#!/usr/bin/env bash
# Decoder RTL regression: Verilator -Wall lint (DEBUG on/off), then four
# vector sets from the model, each run against the bare core and against the
# APB/AXI top:
#   hard      noiseless + RBER 0.003 (converge)
#   hardfail  RBER 0.006 (converges) + 0.0085 (fails; chain fix gives up)
#   soft      3-bit soft read at 4.4 dB and 3.85 dB (50-iteration limit)
#   chain     planted 6-bit parity chains (chain fix rescues, post flips)
# Usage: tb/run_dec_regress.sh <qcldpc binary> <work dir>
set -euo pipefail
bin=$(realpath "${1:?usage: $0 <qcldpc binary> <work dir>}")
mkdir -p "${2:?usage: $0 <qcldpc binary> <work dir>}"
work=$(cd "$2" && pwd)
here=$(cd "$(dirname "$0")" && pwd)
rtl="$here/../rtl"
code="$here/../codes/nand18352_r090_z256.qc"

files=("$rtl/lint.vlt" "$here/../codes/rtl_z256/qc_code_pkg.sv" "$rtl/common/qcldpc_dbg_cnt.sv"
       "$rtl/common/qcldpc_sync_fifo.sv" "$rtl/dec/qcldpc_dec_lane.sv" "$rtl/dec/qcldpc_dec_core.sv"
       "$rtl/dec/qcldpc_dec_top.sv")
for g in "" "-GDEBUG=1'b0"; do
  # shellcheck disable=SC2086
  verilator --lint-only -Wall $g --top-module qcldpc_dec_top "${files[@]}"
  echo "lint ok [${g:-default}]"
done

gen() {  # name, vectors args...
  local name=$1; shift
  [ -d "$work/$name" ] || "$bin" vectors --code "$code" --out "$work/$name" "$@" >/dev/null 2>&1
}
gen hard     --points 0,0.003
gen hardfail --points 0.006,0.0085
gen soft     --channel awgn --points 4.4,3.85
gen chain    --points 0,0.003 --plant-chain 6

fail=0
for set in hard hardfail soft chain; do
  for dut in core top; do
    if out=$("$here/run_dec.sh" "$work/$set" "$dut" 2>&1) && grep -q '^PASS' <<<"$out"; then
      echo "PASS [$set $dut] $(grep -c '^vec.*PASS' <<<"$out") frames"
    else
      echo "FAIL [$set $dut]"; echo "$out" | tail -20; fail=1
    fi
  done
done
exit $fail
