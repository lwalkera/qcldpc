// Channel models for NAND-style evaluation.
//
// The channel produces what the NAND interface delivers: a read pattern of
// read_bits bits per codeword bit. The decoder turns patterns into LLRs through
// its configurable LUT (FixedConfig::llr_lut).
//
// Read-pattern convention (2^k levels, k = read_bits):
//   pattern 0 = most confident '0' (highest cell voltage) ... 2^k-1 = most
//   confident '1'. The MSB is the hard-read bit; for k = 1 the pattern IS the
//   hard-read bit. Any other device encoding (e.g. hard bit + soft/strong bits)
//   is a permutation of these levels and is absorbed by permuting the LUT.
//
//  * BSC  : hard read (read_bits must be 1), raw bit error rate p.
//  * AWGN : BPSK over AWGN at a given Eb/N0 (dB) as a proxy for cell-voltage
//           noise. read_bits = k >= 1 quantises the read into 2^k levels using
//           2^k - 1 thresholds spaced step_sigma * sigma apart, centred on 0.
//           read_bits = 0 is the unquantised channel (float decoder only).
//
// matched_lut() is the channel-matched integer LUT for the current operating
// point (exact level probabilities, scaled so the largest |LLR| hits the max
// integer LLR). The simulator uses it when no fixed LUT is given.
#pragma once

#include <cstdint>
#include <random>
#include <string>
#include <vector>

namespace qcldpc {

struct ChannelConfig {
  enum Kind { BSC, AWGN } kind = BSC;
  int read_bits = 1;         // bits per read pattern (BSC: 1; AWGN: 0 = unquantised)
  int ch_bits = 5;           // integer LLR width (signed) for matched_lut()
  int hard_llr = 0;          // BSC matched-LUT magnitude (0 => 2^(ch_bits-1)-1)
  double step_sigma = 0.4;   // AWGN soft-read threshold spacing in units of sigma (0.4: README "Soft read")
  double llr_scale = 0.0;    // AWGN override of matched-LUT integer scale (0 = auto)
};

class Channel {
 public:
  // param: RBER for BSC, Eb/N0 [dB] for AWGN.
  Channel(const ChannelConfig& cfg, double param, double rate);
  // bits: n transmitted bits. Outputs read patterns and/or real LLRs (either may
  // be null; patterns need read_bits >= 1).
  void transmit(const uint8_t* bits, int n, std::mt19937_64& rng, uint8_t* pattern, double* llr_d) const;
  // Channel-matched integer LUT, indexed by read pattern (2^read_bits entries).
  const std::vector<int>& matched_lut() const { return lut_q_; }
  std::string describe() const;
  double raw_ber() const { return raw_ber_; }

 private:
  ChannelConfig cfg_;
  double param_, sigma_ = 0, raw_ber_ = 0;
  int ch_max_;
  std::vector<double> thr_;     // ascending thresholds
  std::vector<double> lut_d_;   // real LLR per pattern
  std::vector<int> lut_q_;      // integer LLR per pattern
};

}  // namespace qcldpc
