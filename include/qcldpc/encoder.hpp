// Systematic encoder for the dual-diagonal QC-LDPC structure.
//
// Written in circulant-block form so it maps directly onto hardware:
//   1. lambda_r = sum over info circulants (c,s) in layer r of  rot(u_c, s)
//      (exactly the "syndrome of the info part"; can reuse the decoder's
//       banked memory + Nh-wide rotator)
//   2. p0       = rot(sum_r lambda_r, -p0_s_mid)
//   3. p1       = lambda_0 ^ rot(p0, p0_s_end)
//      p_{r+1}  = lambda_r ^ p_r ^ [r == x_row] rot(p0, p0_s_mid)   (accumulator)
// where rot(v, s)[i] = v[(i + s) % z].
#pragma once

#include <cstdint>
#include <vector>

#include "qcldpc/code.hpp"

namespace qcldpc {

class Encoder {
 public:
  explicit Encoder(const QcCode& code) : code_(code) {}
  // info: info_bits bits (one bit per byte, 0/1). Returns n_full() bits
  // (shortened positions are 0).
  std::vector<uint8_t> encode(const std::vector<uint8_t>& info) const;

 private:
  const QcCode& code_;
};

// Extract the transmitted bits (drops shortened positions).
std::vector<uint8_t> to_tx(const QcCode& code, const std::vector<uint8_t>& full);

}  // namespace qcldpc
