#!/usr/bin/env bash
# Build tb/enc_tb.sv + the encoder RTL with Verilator and run it against a
# `qcldpc vectors` set (which provides qc_code_pkg.sv, enc_columns.mem,
# vectors_pkg.sv and vecNNN/{info,parity}.mem).
#
# Usage: tb/run_enc.sh <vector dir> [DATA_W] [DEBUG] [FIFO_DEPTH] [-- plusargs...]
#   e.g. tb/run_enc.sh vectors 64 1 32 -- +seed=7 +in_gap=50 +out_stall=50
set -euo pipefail
dir=$(cd "${1:?usage: $0 <vector dir> [DATA_W] [DEBUG] [FIFO_DEPTH] [-- plusargs]}" && pwd)
shift
dw=${1:-64}; dbg=${2:-1}; depth=${3:-32}
shift $(( $# < 3 ? $# : 3 ))
[ "${1:-}" = "--" ] && shift
here=$(cd "$(dirname "$0")" && pwd)
rtl="$here/../rtl"
build="$dir/obj_enc_w${dw}_d${dbg}_f${depth}"

verilator --binary --timing --timescale 1ns/1ps -Wall -Wno-UNUSEDSIGNAL -Wno-INITIALDLY -Wno-BLKSEQ -j 0 --Mdir "$build" -o enc_tb \
  -GDATA_W="$dw" -GDEBUG="1'b$dbg" -GFIFO_DEPTH="$depth" -GROM_FILE="\"$dir/enc_columns.mem\"" \
  "$rtl/lint.vlt" "$dir/qc_code_pkg.sv" "$dir/vectors_pkg.sv" \
  "$rtl/common/qcldpc_dbg_cnt.sv" "$rtl/common/qcldpc_sync_fifo.sv" \
  "$rtl/enc/qcldpc_enc_core.sv" "$rtl/enc/qcldpc_enc_top.sv" \
  "$here/enc_tb.sv" --top-module enc_tb >"$build.log" 2>&1 || { cat "$build.log"; exit 1; }

"$build/enc_tb" +dir="$dir" "$@"
