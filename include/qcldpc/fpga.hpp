// Block-RAM mapping of the decoder memories onto AMD 7-series (Artix-7 /
// Kintex-7) RAMB36E1 / RAMB18E1 primitives, and which parts it fits.
//
// Each memory is a simple dual-port RAM (one read port, one write port), so
// the 512 x 72 (RAMB36) and 512 x 36 (RAMB18) SDP shapes are allowed. A memory
// takes the cheapest tiling over all aspect ratios. RAMB18 counts as 0.5.
//
// Memories (Nh lanes, G = z / Nh):
//   APP          nb*G x Nh*app_bits     all lanes share one address -> one wide RAM
//   Q FIFO       qbufs*maxdeg x Nh*(app_bits+1)   Q plus the read-time hard decision
//   C2V signs    circulants*G x Nh      one bit per edge
//   C2V records  mb*G x Nh*rec          read and written once per group, so it is
//                                       time-multiplexed over up to min_deg-2 beats
//                                       through a narrower port when that is cheaper
//   input FIFO   n_tx*read_bits/64 x 68 next page while one decodes (RTL page buffer;
//                                       data, tlast and the 3-bit frame command)
//   output FIFO  info_bits/64+1 x 65    decoded page + status while the next decodes
//   schedule ROM circulants x W_SCHED
#pragma once

#include <string>
#include <vector>

#include "qcldpc/code.hpp"
#include "qcldpc/decoder.hpp"

namespace qcldpc {

struct BramItem {
  std::string name;
  long depth = 0;
  int width = 0;
  double bram36 = 0;   // RAMB36 equivalents (RAMB18 = 0.5)
  std::string shape;   // e.g. "5 x 8 of 512x72"
};

std::vector<BramItem> bram7_map(const QcCode& code, const FixedConfig& cfg, int qbufs = 2);
// Table of the mapping plus the 7-series parts it fits (by RAMB36 count).
std::string fpga7_report(const QcCode& code, const FixedConfig& cfg, int qbufs = 2);

}  // namespace qcldpc
