#!/usr/bin/env bash
# Decoder RTL regression: Verilator -Wall lint (DEBUG on/off, FIFO depths
# page / 0 / 64), then four vector sets from the model, each streamed back to
# back (every frame twice) through:
#   core      the bare core, random source gaps and sink stalls
#   top       the APB/AXI top with page buffers (default FIFO depths)
#   top0      the top without FIFOs (as behind a DMA engine), slow sink
#   topsmall  the top with 64-beat FIFOs, one frame at a time (serial)
# Sets:
#   hard      noiseless + RBER 0.003 (converge)
#   hardfail  RBER 0.006 (converges) + 0.0085 (fails; chain fix gives up)
#   soft      3-bit soft read at 4.4 dB and 3.85 dB (50-iteration limit)
#   chain     planted 6-bit parity chains (chain fix rescues, post flips)
#   kbchain   a column-kb bit held wrong by two planted chains (rescued only
#             through a kb candidate: working-set toggles)
# Every frame carries its command on s_axi_st_cmd; even and odd frames select
# different hard-LUT tables (the other two hold a wrong LUT), per configuration.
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
for g in "" "-GDEBUG=1'b0" "-GIN_FIFO_DEPTH=0 -GOUT_FIFO_DEPTH=0" "-GIN_FIFO_DEPTH=64 -GOUT_FIFO_DEPTH=64"; do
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
gen kbchain  --points 0,0.003 --plant-kb-chain 6

fail=0
for set in hard hardfail soft chain kbchain; do
  for dut in core top top0 topsmall; do
    case "$dut" in
      core)     args=(+repeat=2 +in_gap=10 +out_stall=20 +lut_a=1 +lut_b=2);;
      top)      args=(+repeat=2 +out_stall=20 +lut_a=3 +lut_b=0);;
      top0)     args=(+repeat=2 +out_stall=60 +lut_a=0 +lut_b=3);;
      topsmall) args=(+serial=1 +out_stall=20 +lut_a=2 +lut_b=1);;
    esac
    if out=$("$here/run_dec.sh" "$work/$set" "$dut" -- "${args[@]}" 2>&1) && grep -q '^PASS' <<<"$out"; then
      echo "PASS [$set $dut] $(grep -c '^vec.*PASS' <<<"$out") frames; $(grep '^summary' <<<"$out" | cut -d: -f2-)"
    else
      echo "FAIL [$set $dut]"; echo "$out" | tail -20; fail=1
    fi
  done
done
exit $fail
