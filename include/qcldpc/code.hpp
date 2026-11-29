// QC-LDPC code definition and construction.
//
// Conventions
// -----------
//  * The parity-check matrix H is an mb x nb array of z x z blocks. A block is
//    either all-zero or a circulant permutation matrix (CPM) with shift s:
//        H[r*z + i][c*z + (i + s) % z] = 1      for i in [0, z)
//  * Block columns [0, kb) carry information bits, [kb, nb) carry parity.
//  * Codeword bit index p = c*z + j  (c = block column, j = offset in block).
//  * If info_bits < kb*z the tail of the info region [info_bits, kb*z) is
//    shortened: fixed to 0 and never stored/transmitted.
//  * The parity part has the IRA / dual-diagonal structure (as in 802.11n,
//    802.16e, 5G-NR) which gives a trivial linear-time encoder:
//        column kb      : weight 3, rows {0, x_row, mb-1},
//                         shifts {p0_s_end, p0_s_mid, p0_s_end}
//        column kb + j  : weight 2, rows {j-1, j}, shift 0    (j = 1..mb-1)
//  * LLR sign convention: LLR > 0  <=>  bit 0.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace qcldpc {

struct Edge {
  int col;    // block column
  int shift;  // CPM shift in [0, z)
};

struct BuildParams {
  int info_bits = (16384 + 144) * 8;  // user data + metadata (fills the 18352 B page)
  int parity_bits = (18352 - 16528) * 8;  // 1824 B = 57 blocks at z=256
  int z = 256;                        // circulant (lifting) size
  int dv = 4;                         // column weight of information columns
  uint64_t seed = 1;
  bool minimize6 = true;              // also minimise 6-cycles (4-cycles always avoided)
  // Info columns never repeat a shift. Equal shifts s in layers a and b let
  // the column's bit and the dual-diagonal parity chain between rows a and b
  // (same offset) form a (1 + |a-b|, 2) trapping set (README "Error floor").
  bool distinct_shifts = true;
};

struct CycleStats {
  long cycles4 = 0;  // zero-weight 4-cycles in the base graph (each lifts to z cycles)
  long cycles6 = 0;  // zero-weight 6-cycles in the base graph
};

class QcCode {
 public:
  int z = 0, mb = 0, kb = 0, nb = 0;
  int info_bits = 0;
  // Parity-structure parameters (derived by validate()).
  int x_row = 0, p0_s_end = 0, p0_s_mid = 0;
  // One entry per block row ("layer"), in decoding (layer) order. The edge
  // order here is the "natural" order; the hardware processing order for a
  // given Nh is a Schedule (schedule.hpp).
  std::vector<std::vector<Edge>> layers;

  static QcCode build(const BuildParams& p, std::string* log = nullptr);
  static QcCode load(const std::string& path);
  void save(const std::string& path) const;
  // Throws std::runtime_error if the structure is not a valid dual-diagonal QC code.
  void validate();

  int shortened_bits() const { return kb * z - info_bits; }
  int n_full() const { return nb * z; }
  int n_tx() const { return n_full() - shortened_bits(); }
  int parity_bits() const { return mb * z; }
  double rate() const { return double(info_bits) / n_tx(); }
  // Map transmitted index -> full codeword index.
  int tx_to_full(int t) const { return t < info_bits ? t : t + shortened_bits(); }
  // Map full index -> transmitted index, or -1 for shortened (known-zero) bits.
  int full_to_tx(int p) const {
    if (p < info_bits) return p;
    if (p < kb * z) return -1;
    return p - shortened_bits();
  }

  long base_edges() const;  // number of non-zero circulants
  long edges() const { return base_edges() * z; }
  int max_row_degree() const;
  int min_row_degree() const;

  bool is_codeword(const std::vector<uint8_t>& cw) const;
  long syndrome_weight(const std::vector<uint8_t>& cw) const;
  CycleStats count_cycles() const;
  std::string summary() const;

  // Write ROM images / SystemVerilog parameters for the RTL.
  void export_rtl(const std::string& dir) const;
};

}  // namespace qcldpc
