#!/usr/bin/env bash
# Build tb/vec_replay_tb.sv with Verilator against a vector set and replay
# every vector in it.  Usage: tb/run_vectors.sh <vector dir> [build dir]
set -euo pipefail
dir=$(cd "${1:?usage: $0 <vector dir> [build dir]}" && pwd)
here=$(cd "$(dirname "$0")" && pwd)
build=${2:-"$dir/obj_replay"}
nvec=$(sed -n 's/.*NUM_VECTORS *= *\([0-9]*\).*/\1/p' "$dir/vectors_pkg.sv")

verilator --binary -j 0 --Mdir "$build" -o vec_replay \
  "$dir/qc_code_pkg.sv" "$dir/vectors_pkg.sv" "$here/vec_replay_tb.sv" \
  --top-module vec_replay_tb >"$build.log" 2>&1 || { cat "$build.log"; exit 1; }

fail=0
for ((v = 0; v < nvec; v++)); do
  "$build/vec_replay" +dir="$dir" +vec="$v" || fail=1
done
exit $fail
