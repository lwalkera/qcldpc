#include "qcldpc/floor.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <mutex>
#include <random>
#include <sstream>
#include <thread>
#include <unordered_map>

namespace qcldpc {

namespace {

// Tanner-graph adjacency in codeword-bit / check-row indices.
struct Graph {
  int z, mb;
  std::vector<std::vector<std::pair<int, int>>> col_edges;  // per block column: (layer, shift)
  explicit Graph(const QcCode& q) : z(q.z), mb(q.mb), col_edges(q.nb) {
    for (int l = 0; l < q.mb; ++l)
      for (const Edge& e : q.layers[l]) col_edges[e.col].push_back({l, e.shift});
  }
  // Checks (global row = l*z + i) of codeword bit p.
  template <class F>
  void checks_of(int p, F f) const {
    const int c = p / z, j = p % z;
    for (const auto& le : col_edges[c]) f(le.first * z + (j - le.second + z) % z);
  }
};

}  // namespace

std::string TsSearchResult::summary() const {
  std::ostringstream os;
  os << "   a  patterns   min b  mean b   decoder failures\n";
  for (size_t a = 0; a < by_size.size(); ++a) {
    const auto& s = by_size[a];
    if (!s.tried) continue;
    char line[120];
    std::snprintf(line, sizeof line, "%4zu %9ld %7d %7.1f   %ld\n", a, s.tried, s.min_b, s.sum_b / s.tried, s.failed);
    os << line;
  }
  const size_t show = std::min<size_t>(failures.size(), 20);
  if (show) {
    os << "failing patterns (planted (a,b) -> residual (a,b)):\n";
    for (size_t i = 0; i < show; ++i) {
      const auto& f = failures[i];
      os << "  (" << f.a << "," << f.b << ") -> (" << f.res_a << "," << f.res_b << ")"
         << (f.converged ? " wrong codeword" : "") << "  bits";
      for (int b : f.bits) os << " " << b;
      os << "\n";
    }
    if (failures.size() > show) os << "  ... " << failures.size() - show << " more\n";
  }
  return os.str();
}

TsSearchResult impulse_search(const QcCode& q, const FixedConfig& cfg, const TsSearchParams& p) {
  const Graph g(q);
  const int z = q.z;
  // Rows of each check: (block column, shift) list = q.layers[l]; bit of row i: (c, (i + s) % z).
  TsSearchResult res;
  res.by_size.assign(p.max_size + 1, {});
  std::mutex mu;
  std::atomic<long> next{0};
  const long jobs = long(q.nb) * p.trials_per_col;
  const int nthreads = p.threads > 0 ? p.threads : int(std::max(1u, std::thread::hardware_concurrency()));

  auto worker = [&]() {
    FixedDecoder dec(q, cfg);
    std::vector<uint8_t> rd(q.n_tx(), 0), hard;
    std::vector<uint8_t> zero(q.n_full(), 0);
    std::vector<TsSizeStats> local(p.max_size + 1);
    std::vector<TsFailure> lfail;
    for (long job; (job = next++) < jobs;) {
      const int col = int(job / p.trials_per_col);
      std::mt19937_64 rng(p.seed * 0x9E3779B97F4A7C15ull + uint64_t(job) * 0xD1B54A32D192ED03ull);
      std::vector<int> S = {col * z};
      std::unordered_map<int, int> cnt;  // check row -> number of S bits on it
      g.checks_of(S[0], [&](int r) { ++cnt[r]; });
      auto odd_checks = [&]() {
        int b = 0;
        for (const auto& kv : cnt) b += kv.second & 1;
        return b;
      };
      for (int a = 1; a <= p.max_size; ++a) {
        if (a >= p.min_size) {
          // Decode S as the only read errors (all-zero codeword).
          bool tx_ok = true;
          for (int b : S) {
            const int t = q.full_to_tx(b);
            if (t < 0) tx_ok = false;  // shortened bit: cannot be in error
            else rd[t] = 1;
          }
          if (tx_ok) {
            const int b = odd_checks();
            auto& st = local[a];
            ++st.tried;
            st.min_b = std::min(st.min_b, b);
            st.sum_b += b;
            const DecodeResult r = dec.decode_read(rd.data(), hard);
            long ra = 0;
            for (int x = 0; x < q.n_full(); ++x) ra += hard[x];
            if (ra || !r.converged) {
              ++st.failed;
              TsFailure f;
              f.a = a, f.b = b, f.res_a = int(ra), f.res_b = int(q.syndrome_weight(hard)), f.converged = r.converged;
              f.bits = S;
              std::sort(f.bits.begin(), f.bits.end());
              lfail.push_back(f);
            }
          }
          for (int b : S) {
            const int t = q.full_to_tx(b);
            if (t >= 0) rd[t] = 0;
          }
          if (!tx_ok) break;
        }
        if (a == p.max_size) break;
        // Grow: candidate bits on odd checks of S. Adding bit x changes b by
        // dv(x) - 2 * (odd checks of S that x touches); pick the smallest.
        std::unordered_map<int, int> score;  // odd checks touched
        for (const auto& kv : cnt) {
          if (!(kv.second & 1)) continue;
          const int l = kv.first / z, i = kv.first % z;
          for (const Edge& e : q.layers[l]) {
            const int bit = e.col * z + (i + e.shift) % z;
            if (q.full_to_tx(bit) < 0) continue;
            if (std::find(S.begin(), S.end(), bit) != S.end()) continue;
            ++score[bit];
          }
        }
        if (score.empty()) break;
        auto delta_b = [&](const std::pair<const int, int>& kv) {
          return int(g.col_edges[kv.first / z].size()) - 2 * kv.second;
        };
        int best = 1 << 30;
        for (const auto& kv : score) best = std::min(best, delta_b(kv));
        std::vector<int> top;
        for (const auto& kv : score)
          if (delta_b(kv) == best) top.push_back(kv.first);
        std::sort(top.begin(), top.end());  // deterministic order before the random pick
        const int add = top[rng() % top.size()];
        S.push_back(add);
        g.checks_of(add, [&](int r) { ++cnt[r]; });
      }
    }
    std::lock_guard<std::mutex> lk(mu);
    for (int a = 0; a <= p.max_size; ++a) {
      auto& d = res.by_size[a];
      d.tried += local[a].tried;
      d.failed += local[a].failed;
      d.min_b = std::min(d.min_b, local[a].min_b);
      d.sum_b += local[a].sum_b;
    }
    res.failures.insert(res.failures.end(), lfail.begin(), lfail.end());
  };
  std::vector<std::thread> th;
  for (int i = 0; i < nthreads; ++i) th.emplace_back(worker);
  for (auto& t : th) t.join();
  std::sort(res.failures.begin(), res.failures.end(), [](const TsFailure& x, const TsFailure& y) {
    return x.a != y.a ? x.a < y.a : (x.b != y.b ? x.b < y.b : x.bits < y.bits);
  });
  return res;
}

std::vector<ChainStats> parity_chain_sampling(const QcCode& q, const FixedConfig& cfg, double p, int k_min,
                                              int k_max, long frames_per_k, uint64_t seed, int threads) {
  const int z = q.z, nchain_cols = q.mb - 1;  // weight-2 parity columns kb+1 .. kb+mb-1
  std::vector<ChainStats> out;
  const int nthreads = threads > 0 ? threads : int(std::max(1u, std::thread::hardware_concurrency()));
  for (int k = k_min; k <= std::min(k_max, nchain_cols); ++k) {
    std::atomic<long> next{0}, fails{0};
    auto worker = [&]() {
      FixedDecoder dec(q, cfg);
      std::vector<uint8_t> rd(q.n_tx()), hard;
      for (long f; (f = next++) < frames_per_k;) {
        std::mt19937_64 rng(seed * 0x9E3779B97F4A7C15ull + uint64_t(k) * 0xA24BAED4963EE407ull +
                            uint64_t(f) * 0xD1B54A32D192ED03ull);
        std::bernoulli_distribution flip(p);
        for (auto& r : rd) r = uint8_t(flip(rng));
        const int start = 1 + int(rng() % uint64_t(nchain_cols - k + 1));  // parity block j = start..start+k-1
        const int off = int(rng() % uint64_t(z));
        for (int i = 0; i < k; ++i) rd[q.full_to_tx((q.kb + start + i) * z + off)] = 1;
        // The chain is exactly k long: its neighbours along the chain are correct.
        if (start > 1) rd[q.full_to_tx((q.kb + start - 1) * z + off)] = 0;
        if (start + k < q.mb) rd[q.full_to_tx((q.kb + start + k) * z + off)] = 0;
        const DecodeResult r = dec.decode_read(rd.data(), hard);
        bool bad = !r.converged;
        for (int x = 0; x < q.n_full() && !bad; ++x) bad = hard[x] != 0;
        if (bad) ++fails;
      }
    };
    std::vector<std::thread> th;
    for (int i = 0; i < nthreads; ++i) th.emplace_back(worker);
    for (auto& t : th) t.join();
    ChainStats s;
    s.k = k;
    s.frames = frames_per_k;
    s.failures = fails;
    out.push_back(s);
  }
  return out;
}

double parity_chain_floor(const QcCode& q, const std::vector<ChainStats>& st, double p) {
  double fer = 0;
  for (const auto& s : st) fer += double(q.mb - s.k) * q.z * std::pow(p, s.k) * (1 - p) * (1 - p) * s.p_fail();
  return fer;
}

}  // namespace qcldpc
