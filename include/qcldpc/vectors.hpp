// Test-vector dump for the SystemVerilog testbench.
//
// Each vector is one frame: random info -> encode -> channel -> read patterns
// -> FixedDecoder (with the configured schedule), with the decoder's memory
// traffic recorded in RTL issue order. See write_test_vectors() for the files;
// the same description is written to FORMAT.txt in the output directory.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "qcldpc/channel.hpp"
#include "qcldpc/code.hpp"
#include "qcldpc/decoder.hpp"
#include "qcldpc/schedule.hpp"

namespace qcldpc {

struct VectorConfig {
  FixedConfig dec;              // lanes, widths, LUT, read_bits, schedule
  ChannelConfig chan;           // kind and step; read_bits is taken from dec
  std::vector<double> points;   // channel parameter per point (BSC RBER or AWGN Eb/N0); 0 = noiseless
  int frames_per_point = 1;
  uint64_t seed = 1;
  int trace_iters = 0;          // iterations of app_wr/c2v_wr/layer traffic to dump (0 = all)
  PipeParams pipe;              // for the exported schedule package (nh is taken from dec)
  int plant_chain = 0;          // > 0: also flip a run of this many consecutive dual-diagonal
                                // parity bits (random start and offset) in every frame
  int plant_kb_chain = 0;       // > 0: also flip a column-kb bit at a random offset j and two runs
                                // of this many staircase bits that end on its rows in layers x_row
                                // and mb-1, so it stays wrong and the chain fix can only clear it
                                // through a kb candidate
};

// Writes, under dir:
//   FORMAT.txt          file formats (this list, with bit layouts)
//   qc_code_pkg.sv, schedule.mem, layer_degree.mem      code tables (QcCode::export_rtl)
//   sched_nh<N>.mem, group_start_nh<N>.mem, qc_sched_nh<N>_pkg.sv
//                       the schedule the traffic follows (export_schedule)
//   vectors_pkg.sv      NUM_VECTORS and word widths
//   lut.mem             the LLR LUT, 2^read_bits entries
//   vecNNN/             one directory per vector:
//     read.mem          n_tx read patterns, transmitted order, one per line
//     info.mem          info bytes sent (bit p of the info -> byte p/8, bit p%8)
//     parity.mem        parity bytes (encoder output, same bit order)
//     app_wr.mem        every APP write in issue order: {addr, bank[Nh-1], ..., bank[0]}
//     c2v_wr.mem        new C2V records per group: {lane[Nh-1], ..., lane[0]},
//                       record = {sp, idx, min2, min1}
//     layer.mem         one line per processed layer: its early-termination flag
//     et_check.mem      one line per read-only check pass (flags+check)
//     post.mem          APP sign flips of parity-chain post-processing (if rescued)
//     hard.mem          decoded info bytes (decoder hard decisions, same bit order)
//     expect.svh        localparams: converged, layers, line counts, error counts
// Returns a one-line-per-vector summary.
std::string write_test_vectors(const QcCode& code, const VectorConfig& cfg, const std::string& dir);

}  // namespace qcldpc
