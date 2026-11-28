#include "qcldpc/schedule.hpp"

#include <algorithm>
#include <climits>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <numeric>
#include <sstream>
#include <stdexcept>

namespace qcldpc {

namespace {
int clog2(long v) {
  int b = 0;
  while ((1L << b) < v) ++b;
  return b;
}
constexpr long kNever = LONG_MIN / 4;
constexpr int kIters = 4;       // simulated iterations
constexpr int kSteady = 2;      // measured iteration (layer 0 of kSteady to layer 0 of kSteady + 1)
}  // namespace

Schedule Schedule::natural(const QcCode& q, int nh) {
  Schedule s;
  s.nh = nh;
  s.order.resize(q.mb);
  for (int l = 0; l < q.mb; ++l) {
    s.order[l].resize(q.layers[l].size());
    std::iota(s.order[l].begin(), s.order[l].end(), 0);
  }
  s.group_start.assign(q.mb, 0);
  return s;
}

void Schedule::validate(const QcCode& q, int nh_) const {
  if (empty()) return;
  if (nh != nh_) throw std::runtime_error("schedule was made for nh=" + std::to_string(nh) + ", decoder nh=" +
                                          std::to_string(nh_));
  const int G = q.z / nh_;
  if (int(order.size()) != q.mb || int(group_start.size()) != q.mb) throw std::runtime_error("schedule: wrong layer count");
  for (int l = 0; l < q.mb; ++l) {
    const int dc = int(q.layers[l].size());
    if (int(order[l].size()) != dc) throw std::runtime_error("schedule: wrong edge count in layer " + std::to_string(l));
    std::vector<char> seen(dc, 0);
    for (int e : order[l]) {
      if (e < 0 || e >= dc || seen[e]) throw std::runtime_error("schedule: layer " + std::to_string(l) + " is not a permutation");
      seen[e] = 1;
    }
    if (group_start[l] < 0 || group_start[l] >= G) throw std::runtime_error("schedule: bad group_start");
  }
}

std::string PipeStats::summary() const {
  std::ostringstream os;
  os << cycles_per_iter << " cycles/iteration (ideal " << ideal_per_iter << ", +" << stalls_per_iter << " stall cycles, "
     << stalled_reads << " stalled reads)";
  if (!periodic) os << " [not periodic]";
  return os.str();
}

PipeStats simulate_pipeline(const QcCode& q, const Schedule& sched_in, const PipeParams& p,
                            std::vector<PipeEvent>* trace) {
  if (p.nh < 1 || q.z % p.nh) throw std::runtime_error("nh must divide z");
  if (p.latency < 1 || p.w2r < 0 || p.qbufs < 1) throw std::runtime_error("bad pipeline parameters");
  const Schedule sched = sched_in.empty() ? Schedule::natural(q, p.nh) : sched_in;
  sched.validate(q, p.nh);
  const int G = q.z / p.nh;
  const int maxdc = q.max_row_degree();

  std::vector<long> ready(size_t(q.nb) * G, kNever);
  std::vector<std::vector<long>> qbuf(p.qbufs, std::vector<long>(maxdc, kNever));
  std::vector<long> rt(maxdc);
  std::vector<long> iter_start(kIters + 1, 0);
  std::vector<long> iter_stall(kIters, 0), iter_sreads(kIters, 0);
  std::vector<std::vector<long>> layer_stall(kIters, std::vector<long>(q.mb, 0));

  PipeStats st;
  for (int l = 0; l < q.mb; ++l) st.ideal_per_iter += long(q.layers[l].size()) * G;
  st.stall_before.resize(q.mb);

  long tr = 0, tw_free = 0, last_write = kNever;
  long n = 0;
  for (int it = 0; it < kIters; ++it) {
    for (int l = 0; l < q.mb; ++l) {
      const auto& E = q.layers[l];
      const auto& ord = sched.order[l];
      const int dc = int(E.size());
      if (!p.overlap && p.enforce && last_write != kNever && last_write + p.w2r > tr) {
        iter_stall[it] += last_write + p.w2r - tr;
        layer_stall[it][l] += last_write + p.w2r - tr;
        tr = last_write + p.w2r;
      }
      if (l == 0) iter_start[it] = tr;
      if (it == kSteady) st.stall_before[l].assign(size_t(G) * dc, 0);
      for (int k = 0; k < G; ++k) {
        const int g = (sched.group_start[l] + k) % G;
        auto& wb = qbuf[n % p.qbufs];
        for (int e = 0; e < dc; ++e) {
          const Edge& ed = E[ord[e]];
          const size_t w = size_t(ed.col) * G + (g + ed.shift) % G;
          const long t = p.enforce ? std::max({tr, ready[w], wb[e]}) : tr;
          if (trace) trace->push_back({t, n, it, l, k, e, int(w), false});
          if (t > tr) {
            iter_stall[it] += t - tr;
            ++iter_sreads[it];
            layer_stall[it][l] += t - tr;
            if (it == kSteady) st.stall_before[l][size_t(k) * dc + e] = int(t - tr);
          }
          rt[e] = t;
          tr = t + 1;
        }
        const long ws = std::max(rt[dc - 1] + p.latency, tw_free);
        for (int e = 0; e < dc; ++e) {
          const Edge& ed = E[ord[e]];
          const size_t w = size_t(ed.col) * G + (g + ed.shift) % G;
          ready[w] = ws + e + p.w2r;
          wb[e] = ws + e;
          if (trace) trace->push_back({ws + e, n, it, l, k, e, int(w), true});
        }
        tw_free = ws + dc;
        last_write = ws + dc - 1;
        ++n;
      }
    }
  }
  iter_start[kIters] = tr;
  st.cycles_per_iter = iter_start[kSteady + 1] - iter_start[kSteady];
  st.stalls_per_iter = iter_stall[kSteady];
  st.stalled_reads = iter_sreads[kSteady];
  st.layer_stalls = layer_stall[kSteady];
  st.periodic = iter_start[kSteady] - iter_start[kSteady - 1] == st.cycles_per_iter &&
                layer_stall[kSteady - 1] == layer_stall[kSteady];
  return st;
}

long check_trace(const std::vector<PipeEvent>& tr, const PipeParams& p) {
  int nwords = 0, maxpos = 0;
  long ngroups = 0;
  for (const auto& ev : tr) {
    nwords = std::max(nwords, ev.word + 1);
    maxpos = std::max(maxpos, ev.pos + 1);
    ngroups = std::max(ngroups, ev.group + 1);
  }
  // Program order: the trace lists each group's reads, then its writes.
  std::vector<long> seq_last(nwords, -1), expect;
  std::vector<std::vector<std::pair<long, long>>> writes(nwords);  // (time, group)
  std::vector<long> slot_write(size_t(ngroups) * maxpos, kNever);
  for (const auto& ev : tr) {
    if (ev.write) {
      seq_last[ev.word] = ev.group;
      writes[ev.word].push_back({ev.t, ev.group});
      slot_write[size_t(ev.group) * maxpos + ev.pos] = ev.t;
    } else {
      expect.push_back(seq_last[ev.word]);
    }
  }
  for (auto& w : writes) std::sort(w.begin(), w.end());
  long bad = 0;
  size_t ri = 0;
  for (const auto& ev : tr) {
    if (ev.write) continue;
    const long want = expect[ri++];
    // Timed: latest write issued at <= t - w2r.
    const auto& w = writes[ev.word];
    auto it = std::upper_bound(w.begin(), w.end(), std::make_pair(ev.t - p.w2r, LONG_MAX));
    const long seen = it == w.begin() ? -1 : std::prev(it)->second;
    bool ok = seen == want;
    if (ev.group >= p.qbufs) {
      const long tw = slot_write[size_t(ev.group - p.qbufs) * maxpos + ev.pos];
      if (tw != kNever && ev.t < tw) ok = false;
    }
    bad += !ok;
  }
  return bad;
}

int hazard_free_latency(const QcCode& q, const Schedule& s, const PipeParams& p) {
  PipeParams t = p;
  t.enforce = false;
  int margin = -1;
  for (int L = 1; L <= 4 * q.max_row_degree(); ++L) {
    t.latency = L;
    std::vector<PipeEvent> tr;
    simulate_pipeline(q, s, t, &tr);
    if (check_trace(tr, t)) break;
    margin = L;
  }
  return margin;
}

Schedule optimize_schedule(const QcCode& q, const PipeParams& p, std::string* log) {
  Schedule s = Schedule::natural(q, p.nh);
  const int G = q.z / p.nh;
  const int mb = q.mb;
  std::ostringstream os;
  auto stalls = [&](const Schedule& x) { return simulate_pipeline(q, x, p).stalls_per_iter; };
  os << "natural: " << stalls(s) << " stall cycles/iteration\n";

  // 1. Edge order: columns the next layer reads are written early, columns the
  //    previous layer wrote are read late (layers are cyclic across iterations).
  std::vector<std::vector<char>> has(mb, std::vector<char>(q.nb, 0));
  for (int l = 0; l < mb; ++l)
    for (const Edge& e : q.layers[l]) has[l][e.col] = 1;
  for (int l = 0; l < mb; ++l) {
    const int prev = (l + mb - 1) % mb, next = (l + 1) % mb;
    auto cls = [&](int ei) {
      const int c = q.layers[l][ei].col;
      const bool sp = has[prev][c], sn = has[next][c];
      return sn && !sp ? 0 : (!sn && !sp ? 1 : (sn && sp ? 2 : 3));
    };
    std::stable_sort(s.order[l].begin(), s.order[l].end(), [&](int a, int b) { return cls(a) < cls(b); });
  }
  long best = stalls(s);
  os << "shared-column edge order: " << best << "\n";

  // 2. Group starts, greedily layer by layer.
  if (G > 1) {
    for (int l = 1; l < mb && best > 0; ++l) {
      const int keep = s.group_start[l];
      int arg = keep;
      for (int g0 = 0; g0 < G; ++g0) {
        if (g0 == keep) continue;
        s.group_start[l] = g0;
        const long c = stalls(s);
        if (c < best) best = c, arg = g0;
      }
      s.group_start[l] = arg;
    }
    os << "greedy group starts: " << best << "\n";
  }

  // 3. Local search on the layers that stall and their predecessors: group
  //    start changes and edge swaps, first improvement, until no move helps.
  long evals = 0;
  const long max_evals = 200000;
  bool improved = true;
  while (best > 0 && improved && evals < max_evals) {
    improved = false;
    const PipeStats st = simulate_pipeline(q, s, p);
    std::vector<int> cand;
    for (int l = 0; l < mb; ++l)
      if (st.layer_stalls[l] > 0) {
        cand.push_back(l);
        cand.push_back((l + mb - 1) % mb);
      }
    std::sort(cand.begin(), cand.end());
    cand.erase(std::unique(cand.begin(), cand.end()), cand.end());
    for (int l : cand) {
      for (int g0 = 0; g0 < G && !improved; ++g0) {
        if (g0 == s.group_start[l]) continue;
        const int keep = s.group_start[l];
        s.group_start[l] = g0;
        const long c = stalls(s);
        ++evals;
        if (c < best) best = c, improved = true;
        else s.group_start[l] = keep;
      }
      auto& ord = s.order[l];
      for (size_t i = 0; i < ord.size() && !improved && evals < max_evals; ++i)
        for (size_t j = i + 1; j < ord.size() && !improved; ++j) {
          std::swap(ord[i], ord[j]);
          const long c = stalls(s);
          ++evals;
          if (c < best) best = c, improved = true;
          else std::swap(ord[i], ord[j]);
        }
      if (improved) break;
    }
  }
  os << "local search: " << best << " (" << evals << " evaluations)\n";
  if (log) *log += os.str();
  return s;
}

void export_schedule(const QcCode& q, const Schedule& s_in, const PipeParams& p, const PipeStats& st,
                     const std::string& dir) {
  namespace fs = std::filesystem;
  const Schedule s = s_in.empty() ? Schedule::natural(q, p.nh) : s_in;
  s.validate(q, p.nh);
  fs::create_directories(dir);
  const int G = q.z / p.nh;
  const std::string tag = "nh" + std::to_string(p.nh);
  const int wcol = std::max(1, clog2(q.nb));
  const int wsh = std::max(1, clog2(q.z));
  const int wword = 1 + wcol + wsh;
  const int wg = std::max(1, clog2(G));
  char buf[64];
  {
    std::ofstream f(fs::path(dir) / ("sched_" + tag + ".mem"));
    const int hexd = (wword + 3) / 4;
    for (int l = 0; l < q.mb; ++l) {
      const auto& E = q.layers[l];
      for (size_t i = 0; i < E.size(); ++i) {
        const Edge& e = E[s.order[l][i]];
        const uint64_t w =
            (uint64_t(i + 1 == E.size()) << (wcol + wsh)) | (uint64_t(e.col) << wsh) | uint64_t(e.shift);
        std::snprintf(buf, sizeof buf, "%0*llx\n", hexd, (unsigned long long)w);
        f << buf;
      }
    }
  }
  {
    std::ofstream f(fs::path(dir) / ("group_start_" + tag + ".mem"));
    for (int g : s.group_start) {
      std::snprintf(buf, sizeof buf, "%0*x\n", (wg + 3) / 4, unsigned(g));
      f << buf;
    }
  }
  int max_stall = 0;
  for (const auto& v : st.stall_before)
    for (int x : v) max_stall = std::max(max_stall, x);
  const fs::path stall_path = fs::path(dir) / ("stall_" + tag + ".mem");
  if (max_stall > 0) {
    std::ofstream f(stall_path);
    const int hexd = (clog2(max_stall + 1) + 3) / 4;
    for (const auto& v : st.stall_before)
      for (int x : v) {
        std::snprintf(buf, sizeof buf, "%0*x\n", std::max(1, hexd), unsigned(x));
        f << buf;
      }
  } else {
    fs::remove(stall_path);
  }
  {
    std::ofstream f(fs::path(dir) / ("qc_sched_" + tag + "_pkg.sv"));
    f << "// Auto-generated by qcldpc. Do not edit.\n"
      << "// Schedule for NH lanes: sched_" << tag << ".mem (edge order, same word format as schedule.mem),\n"
      << "// group_start_" << tag << ".mem (group g = (start + k) mod G for slot k)"
      << (max_stall ? ", stall_" + tag + ".mem (stall cycles before each read)" : std::string()) << ".\n"
      << "package qc_sched_" << tag << "_pkg;\n"
      << "  localparam int NH              = " << p.nh << ";\n"
      << "  localparam int G               = " << G << ";\n"
      << "  localparam int W_G             = " << wg << ";\n"
      << "  // pipeline assumptions the schedule was checked against\n"
      << "  localparam int PIPE_LATENCY    = " << p.latency << ";  // last read issue -> first write issue\n"
      << "  localparam int W2R             = " << p.w2r << ";  // write issue -> earliest read seeing it\n"
      << "  localparam int Q_BUFS          = " << p.qbufs << ";\n"
      << "  localparam int CYCLES_PER_ITER = " << st.cycles_per_iter << ";\n"
      << "  localparam int STALLS_PER_ITER = " << st.stalls_per_iter << ";\n"
      << "  // the schedule needs no hazard/stall logic for any pipeline latency <= this\n"
      << "  localparam int MAX_HAZARD_FREE_LATENCY = " << hazard_free_latency(q, s, p) << ";\n"
      << "  localparam bit HAS_STALL_TABLE = 1'b" << (max_stall ? 1 : 0) << ";\n"
      << "endpackage\n";
  }
}

}  // namespace qcldpc
