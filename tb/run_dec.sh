#!/usr/bin/env bash
# Build tb/dec_tb.sv + the decoder core with Verilator and run it against a
# `qcldpc vectors` set (Nh = 64 schedule, DATA_W = 64).
# Usage: tb/run_dec.sh <vector dir> [core|top|top0|topsmall] [-- plusargs...]
#   e.g. top -- +first=2 +count=1 +repeat=3 +in_gap=20 +out_stall=50 +serial=1
#   core:     qcldpc_dec_core with direct configuration (default)
#   top:      qcldpc_dec_top configured and checked over APB, page-sized FIFOs (default depths)
#   top0:     the same with no FIFOs (depth 0, as behind a DMA engine)
#   topsmall: the same with 64-beat distributed-RAM FIFOs
set -euo pipefail
dir=$(cd "${1:?usage: $0 <vector dir> [-- plusargs]}" && pwd)
shift
dut=core
case "${1:-}" in core|top|top0|topsmall) dut=$1; shift;; esac
[ "${1:-}" = "--" ] && shift
here=$(cd "$(dirname "$0")" && pwd)
rtl="$here/../rtl"
build="$dir/obj_dec_$dut"
usetop=1; fifo=()
case "$dut" in
  core)     usetop=0;;
  top0)     fifo=(-GIN_FIFO_DEPTH=0 -GOUT_FIFO_DEPTH=0);;
  topsmall) fifo=(-GIN_FIFO_DEPTH=64 -GOUT_FIFO_DEPTH=64);;
esac

verilator --binary --timing --timescale 1ns/1ps -Wall -Wno-UNUSEDSIGNAL -Wno-INITIALDLY -Wno-BLKSEQ -O3 -j 0 \
  --Mdir "$build" -o dec_tb -GVDIR="\"$dir\"" -GUSE_TOP="1'b$usetop" "${fifo[@]}" \
  "$rtl/lint.vlt" "$dir/qc_code_pkg.sv" "$dir/vectors_pkg.sv" \
  "$rtl/common/qcldpc_dbg_cnt.sv" "$rtl/common/qcldpc_sync_fifo.sv" \
  "$rtl/dec/qcldpc_dec_lane.sv" "$rtl/dec/qcldpc_dec_core.sv" "$rtl/dec/qcldpc_dec_top.sv" \
  "$here/dec_tb.sv" --top-module dec_tb >"$build.log" 2>&1 || { cat "$build.log"; exit 1; }

"$build/dec_tb" +dir="$dir" "$@"
