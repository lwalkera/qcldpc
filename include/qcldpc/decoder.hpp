// Layered min-sum decoders.
//
// FixedDecoder is the bit-accurate reference for the RTL. It models the
// partially-parallel architecture literally:
//
//  * Input front end: each codeword bit arrives as a read pattern of read_bits
//    bits (1 = hard read, 3 = 3-bit soft read; see channel.hpp for the level
//    convention). LLR = llr_lut[pattern], a 2^read_bits-entry table of signed
//    ch_bits values that is run-time configurable (CSRs in the RTL). Entries
//    may be asymmetric or zero (erasure); |entry| <= 2^(ch_bits-1)-1.
//  * Nh check-node lanes (CNUs), each processing one edge per clock
//    (edge-serial / "block-serial" min-sum). Nh must divide z; G = z / Nh.
//  * APP memory: Nh banks, each nb*G words of app_bits. Bit j of block column c
//    lives in bank j / G at address c*G + (j % G)  (layout of Zhang et al.).
//  * A layer (block row) is processed as G row-groups. Group g covers rows
//    i = g + t*G for lane t = 0..Nh-1. For a circulant (c, s):
//        u = (g + s) mod z,  q = u / G,  a = u mod G
//        lane t reads bank (q + t) mod Nh at address c*G + a
//    i.e. all lanes read the SAME address, followed by an Nh-wide rotate by q.
//    Rows of one group never share a column, so groups are conflict-free and the
//    result is independent of Nh (the test-suite checks this).
//  * Per row the C2V state is stored compressed: post-offset min1, min2,
//    idx(min1), sign product, and one sign bit per edge.
//  * Per group: phase 1 (read dc edges): Q = sat(APP - R_old), track min1/min2;
//    phase 2 (write dc edges): APP = sat(Q + R_new).
//  * Early termination (cheap, exact): a layer is "clean" if the parity of the
//    APP hard decisions read for each of its rows is even AND no APP sign flips
//    when the layer writes back. mb consecutive clean layers  => the hard
//    decision was constant over a whole sweep and satisfies every check.
//
// FloatDecoder is the same schedule in double precision, used to measure the
// quantisation loss of the fixed-point configuration.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "qcldpc/code.hpp"
#include "qcldpc/schedule.hpp"

namespace qcldpc {

struct FixedConfig {
  int nh = 64;          // parallel CN lanes; must divide z (64: 400 Mbit/s target, see README)
  int ch_bits = 4;      // channel LLR width (signed, symmetric)
  int app_bits = 8;     // APP / Q width
  int c2v_bits = 6;     // C2V width incl. sign (magnitude <= 2^(c2v_bits-1)-1)
  int norm_num = 3;     // if > 0: normalised min-sum m' = (m * norm_num) >> norm_shift
  int norm_shift = 2;   //   default 3/4  (m - (m >> 2) in hardware)
  int offset = 1;       // used when norm_num == 0: offset min-sum m' = max(m - offset, 0)
  int max_iter = 20;
  bool early_term = true;
  int read_bits = 1;            // read-pattern width: 1 = hard read, 3 = 3-bit soft read (1..4)
  std::vector<int> llr_lut;     // LLR per read pattern, 2^read_bits entries; empty => default_llr_lut()
  Schedule schedule;            // edge / group order (schedule.hpp); empty => natural order
};

// Default LUT: linear and symmetric over the 2^read_bits levels, from +max
// (pattern 0, strong '0') to -max (strong '1'). Hard read: {+max, -max};
// 3-bit read with ch_bits 4: {7,5,3,1,-1,-3,-5,-7}.
std::vector<int> default_llr_lut(int read_bits, int ch_bits);
// Parse "a,b,c,..." into a LUT (no range checking; see check_llr_lut).
std::vector<int> parse_llr_lut(const std::string& s);
// Throws unless lut has 2^read_bits entries, each within +/-(2^(ch_bits-1)-1).
void check_llr_lut(int read_bits, int ch_bits, const std::vector<int>& lut);

struct DecodeResult {
  bool converged = false;  // early-termination criterion met
  int layers = 0;          // layers processed (iterations = layers / mb)
};

// Optional hook that sees the decoder's memory traffic in RTL issue order
// (layer, group slot, schedule position). Used for the testbench vector dump.
class DecodeObserver {
 public:
  virtual ~DecodeObserver() = default;
  // One APP write: all Nh banks at bank address addr (= col * G + a).
  // bank_data[b] is the value written to bank b.
  virtual void app_write(int /*layer*/, int /*slot*/, int /*pos*/, int /*addr*/, const int16_t* /*bank_data*/) {}
  // New compressed C2V records of one group, in lane order (row = layer*z + group + lane*G).
  virtual void c2v_write(int /*layer*/, int /*slot*/, int /*group*/, const uint8_t* /*m1*/, const uint8_t* /*m2*/,
                         const uint16_t* /*idx*/, const uint8_t* /*sp*/) {}
  virtual void layer_done(int /*layer*/, bool /*clean*/) {}
};

class FixedDecoder {
 public:
  FixedDecoder(const QcCode& code, const FixedConfig& cfg);
  // pattern: n_tx() read patterns (each < 2^read_bits), mapped through llr_lut.
  // This is the RTL input interface. hard: resized to n_full() hard decisions.
  DecodeResult decode_read(const uint8_t* pattern, std::vector<uint8_t>& hard);
  // llr: n_tx() channel LLRs already quantised to ch_bits (bypasses the LUT).
  DecodeResult decode(const int8_t* llr, std::vector<uint8_t>& hard);
  // Replace the LUT at run time (validated like the constructor's).
  void set_llr_lut(const std::vector<int>& lut);
  // Observer for the next decodes (nullptr = none). Not owned.
  void set_observer(DecodeObserver* obs) { obs_ = obs; }
  const FixedConfig& config() const { return cfg_; }

 private:
  bool process_layer(int l);
  int sat_app(int v) const { return v > app_max_ ? app_max_ : (v < -app_max_ ? -app_max_ : v); }
  int adjust(int m) const;

  const QcCode& code_;
  FixedConfig cfg_;
  std::vector<std::vector<Edge>> lay_;       // layers in schedule edge order
  std::vector<int> gstart_;                  // per-layer first group
  int G_, wpb_, app_max_, mag_max_, ch_max_;
  std::vector<int16_t> app_;                 // [bank][c*G + a]
  std::vector<uint8_t> m1_, m2_, sp_;        // per row
  std::vector<uint16_t> idx_;                // per row
  std::vector<uint8_t> sign_;                // per edge: [(edge_off[l]+e)*z + i]
  std::vector<long> edge_off_;
  std::vector<int8_t> in_llr_;               // LUT output for decode_read
  std::vector<int16_t> q_;                   // Q FIFO [e][lane]
  std::vector<uint8_t> hd_;                  // APP sign at read [e][lane]
  std::vector<int> lm1_, lm2_, lidx_;        // lane running state
  std::vector<uint8_t> lsp_, lpar_;
  DecodeObserver* obs_ = nullptr;
  std::vector<int16_t> ob_app_;              // observer buffers
  std::vector<uint8_t> ob_m1_, ob_m2_, ob_sp_;
  std::vector<uint16_t> ob_idx_;
};

struct FloatConfig {
  double alpha = 0.8;   // normalised min-sum factor (used when beta == 0)
  double beta = 0.0;    // offset min-sum offset (used when > 0)
  int max_iter = 20;
  bool early_term = true;
};

class FloatDecoder {
 public:
  FloatDecoder(const QcCode& code, const FloatConfig& cfg);
  DecodeResult decode(const double* llr, std::vector<uint8_t>& hard);

 private:
  const QcCode& code_;
  FloatConfig cfg_;
  std::vector<double> app_, m1_, m2_, q_;
  std::vector<uint16_t> idx_;
  std::vector<uint8_t> sp_, sign_;
  std::vector<long> edge_off_;
};

// Rough architecture cost / throughput estimate for a FixedConfig.
// sched: optional simulated pipeline result for the schedule in use.
std::string hw_report(const QcCode& code, const FixedConfig& cfg, double fclk_mhz, double avg_iter,
                      int pipe_latency = 8, const PipeStats* sched = nullptr);

}  // namespace qcldpc
