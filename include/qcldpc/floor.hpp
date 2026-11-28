// Error-floor analysis: search for small trapping sets of the hard-decision
// decoder.
//
// impulse_search() grows error clusters shaped like trapping sets and checks
// whether the fixed decoder clears each one on its own. For every block
// column c (offset 0 suffices: shifting every bit by the same amount within
// its block is a code automorphism, and the layered decoder is equivariant
// under it) and every trial:
//   S = {bit (c, 0)}; repeat: among bits not in S that touch an odd
//   (unsatisfied) check of S, add one that minimises the new b, i.e. with the
//   smallest dv(x) - 2 * (odd checks of S it touches) (random tie-break).
//   After each addition S is an (a, b) pattern: a = |S|, b = odd checks.
// Each pattern of size min_size..max_size is decoded as the only read errors
// on the all-zero codeword (the code is linear and the BSC decoder symmetric,
// so this is without loss of generality). A pattern the decoder does not
// clear is a trapping set that sets an error floor of roughly
// (count of such sets) * p^a.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "qcldpc/code.hpp"
#include "qcldpc/decoder.hpp"

namespace qcldpc {

struct TsSearchParams {
  int min_size = 3;
  int max_size = 12;
  int trials_per_col = 4;
  uint64_t seed = 1;
  int threads = 0;  // 0 = hardware concurrency
};

struct TsFailure {
  int a = 0, b = 0;          // planted pattern
  int res_a = 0, res_b = 0;  // residual errors / unsatisfied checks after decoding
  bool converged = false;    // converged to a wrong codeword
  std::vector<int> bits;     // planted codeword bit indices
};

struct TsSizeStats {
  long tried = 0, failed = 0;
  int min_b = 1 << 30;
  double sum_b = 0;
};

struct TsSearchResult {
  std::vector<TsSizeStats> by_size;  // index = a
  std::vector<TsFailure> failures;   // all failing patterns
  std::string summary() const;
};

TsSearchResult impulse_search(const QcCode& code, const FixedConfig& cfg, const TsSearchParams& p);

// Importance sampling of dual-diagonal parity chains. Parity block columns
// kb+1 .. kb+mb-1 have weight 2 with shift 0, so k consecutive ones at the same
// offset form an (a, b) = (k, 2) pattern. For each k, plant such a chain (random
// start column and offset) on the all-zero codeword, add BSC noise at p on every
// other transmitted bit, decode, and count failures (not converged or wrong).
// The chain's contribution to the frame error rate is then about
//   sum_k (mb - k) * z * p^k * (1 - p)^2 * P(fail | k).
struct ChainStats {
  int k = 0;
  long frames = 0, failures = 0;
  double p_fail() const { return frames ? double(failures) / frames : 0; }
};
std::vector<ChainStats> parity_chain_sampling(const QcCode& code, const FixedConfig& cfg, double p, int k_min,
                                              int k_max, long frames_per_k, uint64_t seed, int threads = 0);
// Floor estimate from the sampling result (formula above).
double parity_chain_floor(const QcCode& code, const std::vector<ChainStats>& st, double p);

}  // namespace qcldpc
