// Channel models for NAND-style evaluation.
//
//  * BSC  : hard read with raw bit error rate p. Integer LLR = +/- hard_llr.
//  * AWGN : BPSK over AWGN at a given Eb/N0 (dB) as a proxy for cell-voltage
//           noise. With soft_bits = b >= 1 the read is quantised into 2^b bins
//           (2^b - 1 thresholds spaced step_sigma * sigma apart, centred on 0),
//           like a NAND soft read; each bin maps to an LLR through a LUT built
//           from the exact bin probabilities, scaled so the outermost bin hits
//           the max integer LLR. soft_bits = 0 = unquantised channel.
#pragma once

#include <cstdint>
#include <random>
#include <string>
#include <vector>

namespace qcldpc {

struct ChannelConfig {
  enum Kind { BSC, AWGN } kind = BSC;
  int ch_bits = 4;           // integer LLR width (signed)
  int hard_llr = 0;          // BSC integer magnitude (0 => 2^(ch_bits-1)-1)
  int soft_bits = 3;         // AWGN read resolution (0 = unquantised)
  double step_sigma = 0.5;   // AWGN soft-read threshold spacing in units of sigma
  double llr_scale = 0.0;    // AWGN override of integer LLR scale (0 = auto)
};

class Channel {
 public:
  // param: RBER for BSC, Eb/N0 [dB] for AWGN.
  Channel(const ChannelConfig& cfg, double param, double rate);
  // bits: n transmitted bits. Outputs integer and real LLRs (either may be null).
  void transmit(const uint8_t* bits, int n, std::mt19937_64& rng, int8_t* llr_q, double* llr_d) const;
  std::string describe() const;
  double raw_ber() const { return raw_ber_; }

 private:
  ChannelConfig cfg_;
  double param_, sigma_ = 0, raw_ber_ = 0;
  int ch_max_;
  std::vector<double> thr_, bin_llr_;
  std::vector<int> bin_q_;
  double scale_ = 1;
};

}  // namespace qcldpc
