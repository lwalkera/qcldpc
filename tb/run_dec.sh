#!/usr/bin/env bash
# Build tb/dec_tb.sv + the decoder core with Verilator and run it against a
# `qcldpc vectors` set (Nh = 64 schedule, DATA_W = 64).
# Usage: tb/run_dec.sh <vector dir> [core|top] [-- plusargs...]   e.g. top -- +first=2 +count=1
#   core: qcldpc_dec_core with direct configuration (default)
#   top:  qcldpc_dec_top configured and checked over APB
set -euo pipefail
dir=$(cd "${1:?usage: $0 <vector dir> [-- plusargs]}" && pwd)
shift
dut=core
if [ "${1:-}" = "core" ] || [ "${1:-}" = "top" ]; then dut=$1; shift; fi
[ "${1:-}" = "--" ] && shift
here=$(cd "$(dirname "$0")" && pwd)
rtl="$here/../rtl"
build="$dir/obj_dec_$dut"
usetop=0; [ "$dut" = "top" ] && usetop=1

verilator --binary --timing --timescale 1ns/1ps -Wall -Wno-UNUSEDSIGNAL -Wno-INITIALDLY -Wno-BLKSEQ -O3 -j 0 \
  --Mdir "$build" -o dec_tb -GVDIR="\"$dir\"" -GUSE_TOP="1'b$usetop" \
  "$rtl/lint.vlt" "$dir/qc_code_pkg.sv" "$dir/vectors_pkg.sv" \
  "$rtl/common/qcldpc_dbg_cnt.sv" "$rtl/common/qcldpc_sync_fifo.sv" \
  "$rtl/dec/qcldpc_dec_lane.sv" "$rtl/dec/qcldpc_dec_core.sv" "$rtl/dec/qcldpc_dec_top.sv" \
  "$here/dec_tb.sv" --top-module dec_tb >"$build.log" 2>&1 || { cat "$build.log"; exit 1; }

"$build/dec_tb" +dir="$dir" "$@"
