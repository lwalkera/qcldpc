#!/usr/bin/env bash
# Resource estimate for AMD 7-series with open-source tools: sv2v converts the
# SystemVerilog to Verilog, Yosys maps it with synth_xilinx -family xc7 and
# reports LUT / FF / CARRY4 / LUT-RAM / block-RAM counts per module.
# No timing: use Vivado for that.
#
# Usage: syn/run_yosys.sh <dec|enc> <work dir> [sv2v binary]
#   sv2v: https://github.com/zachjs/sv2v (v0.0.12 tested), default: sv2v on PATH
#   Yosys 0.33 tested. The decoder takes about 6 minutes and 1.4 GB.
set -euo pipefail
top=${1:?usage: $0 <dec|enc> <work dir> [sv2v]}
mkdir -p "${2:?usage: $0 <dec|enc> <work dir> [sv2v]}"
work=$(cd "$2" && pwd)
sv2v=${3:-sv2v}
here=$(cd "$(dirname "$0")" && pwd)
rtl="$here/../rtl"
tables="$here/../codes/rtl_z256"   # ROM images ($readmemh paths are relative)

common=("$tables/qc_code_pkg.sv" "$rtl/common/qcldpc_dbg_cnt.sv" "$rtl/common/qcldpc_sync_fifo.sv")
case "$top" in
  dec) files=("${common[@]}" "$rtl/dec/qcldpc_dec_lane.sv" "$rtl/dec/qcldpc_dec_core.sv" "$rtl/dec/qcldpc_dec_top.sv");;
  enc) files=("${common[@]}" "$rtl/enc/qcldpc_enc_core.sv" "$rtl/enc/qcldpc_enc_top.sv");;
  *) echo "unknown top: $top" >&2; exit 1;;
esac

"$sv2v" -D SYNTHESIS -w "$work/$top.v" "${files[@]}"
cd "$tables"
yosys -q -l "$work/$top.log" -p "read_verilog $work/$top.v; synth_xilinx -family xc7 -top qcldpc_${top}_top; tee -o $work/${top}_stat.txt stat"

# per-module summary: logic LUTs, LUT-RAM (RAM32M/RAM64M = 4 LUTs), FFs, block RAM
awk '
  /^=== /       { m = $2; sub(/.*\\/, "", m) }
  /LUT[1-6] /   { lut[m] += $2 }
  /RAM(32|64)M/ { lram[m] += 4 * $2 }
  /FD[RSCP]E/   { ff[m] += $2 }
  /RAMB36E1/    { b36[m] += $2 }
  /RAMB18E1/    { b36[m] += 0.5 * $2 }
  END {
    printf "%-24s %8s %8s %8s %8s\n", "module (per instance)", "LUT", "LUTRAM", "FF", "RAMB36"
    for (m in lut) printf "%-24s %8d %8d %8d %8.1f\n", m, lut[m], lram[m], ff[m], b36[m]
  }' "$work/${top}_stat.txt"
