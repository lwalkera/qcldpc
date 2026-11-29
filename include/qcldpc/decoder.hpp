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
//  * Early termination: see EtMode below (default FlagsCheck). Legacy rule:
//    a layer is "clean" if the parity of the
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

// Early-termination rule (all exact: stop => hard decision is a codeword).
//  * Sweep    : a layer is clean if every row's read-time hard-decision parity
//               is even and no APP sign flips on write-back; stop after mb
//               consecutive clean layers (one full confirming sweep).
//  * Flags    : one verified flag per layer. After layer l: flags of the other
//               layers sharing a block column in which l flipped any APP sign
//               are cleared, then flag l = every row's parity of the APP signs
//               l wrote is even. Stop when all mb flags are set.
//  * FlagsCheck: Flags, plus read-only checks. If, after layer l, at most
//               et_check_max layers are unverified and l flipped no APP sign,
//               a check is armed. It runs after the NEXT layer (l+1, which an
//               overlapped pipeline has already started) unless that layer
//               finishes the decode: the decoder drains the pipeline and
//               reads the still-unverified layers, computing each row's
//               parity of the current hard decisions; passing layers become
//               verified. A layer that fails is not checked again until it is
//               processed or invalidated. Decoding resumes at layer l+2.
//  * Syndrome : oracle (not for hardware): full syndrome kept up to date on
//               every sign flip; stop at the first layer boundary where it is 0.
enum class EtMode { Sweep, Flags, FlagsCheck, Syndrome };

struct FixedConfig {
  int nh = 64;          // parallel CN lanes; must divide z (64: 400 Mbit/s target, see README)
  int ch_bits = 5;      // channel LLR width (signed, symmetric); 5/9/7 default, 4/8/6 saves BRAM (README)
  int app_bits = 9;     // APP / Q width
  int c2v_bits = 7;     // C2V width incl. sign (magnitude <= 2^(c2v_bits-1)-1)
  int norm_num = 3;     // if > 0: normalised min-sum m' = (m * norm_num) >> norm_shift
  int norm_shift = 2;   //   default 3/4  (m - (m >> 2) in hardware)
  int offset = 1;       // used when norm_num == 0: offset min-sum m' = max(m - offset, 0)
  int max_iter = 30;           // hard reads; 30: see README "Error floor" (20 -> 30 cuts FER at RBER 0.007 about 5x)
  int max_iter_soft = 50;      // soft re-reads (read_bits > 1); rare retries, so latency matters less
  // Iteration limit for this configuration's read mode (a run-time register in the RTL).
  int iter_limit() const { return read_bits > 1 ? max_iter_soft : max_iter; }
  bool early_term = true;
  EtMode et_mode = EtMode::FlagsCheck;
  int et_check_max = 4;         // FlagsCheck trigger: max unverified layers
  // Parity-chain post-processing after a failed decode (see chain_fix()).
  bool chain_fix = true;
  int chain_fix_max_unsat = 16; // give up if more checks are unsatisfied
  int read_bits = 1;            // read-pattern width: 1 = hard read, 3 = 3-bit soft read (1..4)
  std::vector<int> llr_lut;     // LLR per read pattern, 2^read_bits entries; empty => default_llr_lut()
  Schedule schedule;            // edge / group order (schedule.hpp); empty => natural order
};

// Default LUT, symmetric, from +max (pattern 0, strong '0') to -max (strong
// '1'). Hard read: {+max, -max}. 3-bit read: the shape tuned by simulation
// (README "Soft read"), 15,10,6,2 scaled to max: {15,10,6,2,-2,-6,-10,-15}
// at ch_bits 5, {7,5,3,1,-1,-3,-5,-7} at ch_bits 4. Other widths: linear.
std::vector<int> default_llr_lut(int read_bits, int ch_bits);
// Parse "a,b,c,..." into a LUT (no range checking; see check_llr_lut).
std::vector<int> parse_llr_lut(const std::string& s);
// Throws unless lut has 2^read_bits entries, each within +/-(2^(ch_bits-1)-1).
void check_llr_lut(int read_bits, int ch_bits, const std::vector<int>& lut);

struct DecodeResult {
  bool converged = false;  // early-termination criterion met
  int layers = 0;          // layers processed (iterations = layers / mb)
  int check_layers = 0;    // FlagsCheck: read-only layer checks
  int checks = 0;          // FlagsCheck: check passes (each costs one pipeline drain)
  int chain_fix = 0;       // 1: failed decode rescued by parity-chain post-processing
  int post_sweeps = 0;     // read-only syndrome sweeps spent in post-processing
  // Read-port cycles: processed + checked layers (dc * G each), post-processing
  // sweeps (mb layers each), plus a drain of (max_row_degree + latency) per
  // check pass. Assumes a stall-free schedule.
  long cycles(const QcCode& code, int nh, int latency = 8) const;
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
  // FlagsCheck: a read-only check pass after `after_layers` processed layers.
  virtual void et_check(int /*after_layers*/, const std::vector<int>& /*checked*/,
                        const std::vector<char>& /*passed*/) {}
  // Accepted parity-chain post-processing: the APP sign of bank `bank` at
  // bank address `addr` was flipped (v -> -v, and 0 -> -1). Called after decoding.
  virtual void post_flip(int /*addr*/, int /*bank*/) {}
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
  // APP value of codeword bit p (block column p / z, offset p % z) after the last decode.
  int app_value(int p) const {
    const int c = p / code_.z, j = p % code_.z;
    return app_[(size_t(c) * G_ + (j % G_)) * cfg_.nh + size_t(j / G_)];
  }

 private:
  bool process_layer(int l);
  void et_init();
  bool et_after_layer(int l, bool clean, DecodeResult& res);  // true => converged
  bool layer_satisfied(int l) const;         // read-only parity check of layer l
  // Parity-chain post-processing. Dual-diagonal parity columns kb+1..kb+mb-1
  // (weight 2, shift 0) form chains; a run of wrong chain bits at offset t
  // between rows a and b leaves exactly rows (a, t) and (b, t) unsatisfied,
  // and min-sum cannot clear it (an absorbing set). After a failed decode:
  // compute the syndrome (one read-only sweep); give up if more than
  // chain_fix_max_unsat rows are unsatisfied. Try, in turn, no flip and each
  // bit of the weight-3 parity column kb implied by an unsatisfied row: after
  // toggling that bit's rows, every offset must hold an even number of
  // unsatisfied rows; pair them in row order and flip the chain bits between
  // each pair (APP v -> -v, 0 -> -1). Accept only if the syndrome is then zero (one
  // verification sweep per attempt). Exact: success => codeword. Info bits are
  // never flipped.
  bool chain_fix(DecodeResult& res);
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
  std::vector<int16_t> lm1_, lm2_, lidx_;    // lane running state
  std::vector<int16_t> lsp_, lpar_;
  std::vector<int16_t> ln_L_, ln_A_;         // rotated APP word (lane order)
  std::vector<int16_t> ln_r1_, ln_r2_, ln_ri_, ln_rs_;  // C2V record per lane (old, then new)
  DecodeObserver* obs_ = nullptr;
  // early-termination state
  std::vector<std::vector<std::pair<int, int>>> col_edges_;  // per block column: (layer, shift)
  bool layer_wok_ = true;                    // Flags: all rows' write-time parity even
  std::vector<char> col_flip_;               // Flags: block column had a sign flip in this layer
  std::vector<int> flip_cols_;
  std::vector<char> ok_;                     // Flags: per-layer verified
  std::vector<char> failed_;                 // FlagsCheck: checked and failed since last change
  std::vector<long> layer_cycles_;           // per layer dc * G
  int n_ok_ = 0;
  std::vector<int> flip_bits_;               // Syndrome: codeword bits flipped in this layer
  std::vector<uint8_t> syn_;                 // Syndrome: per row
  long unsat_ = 0;
  int clean_run_ = 0;                        // Sweep
  bool check_armed_ = false;                 // FlagsCheck
  std::vector<int> chk_layers_;
  std::vector<char> chk_pass_;
  std::vector<int16_t> wpar_;                // per-lane write-time parity
  std::vector<int16_t> ob_app_;              // observer buffers
  std::vector<uint8_t> ob_m1_, ob_m2_, ob_sp_;
  std::vector<uint16_t> ob_idx_;
};

struct FloatConfig {
  double alpha = 0.8;   // normalised min-sum factor (used when beta == 0)
  double beta = 0.0;    // offset min-sum offset (used when > 0)
  int max_iter = 30;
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
