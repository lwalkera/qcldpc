// qcldpc - QC-LDPC code construction, encoding and bit-accurate decoder model.
#include <atomic>
#include <condition_variable>
#include <fstream>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <thread>

#include "qcldpc/channel.hpp"
#include "qcldpc/code.hpp"
#include "qcldpc/decoder.hpp"
#include "qcldpc/encoder.hpp"
#include "qcldpc/floor.hpp"
#include "qcldpc/fpga.hpp"
#include "qcldpc/schedule.hpp"
#include "qcldpc/vectors.hpp"

using namespace qcldpc;

namespace {

const char* kUsage = R"(usage: qcldpc <command> [options]

commands
  build   construct a code       (--out FILE [--export DIR])
  info    print code + cycle statistics + hardware estimate
  sched   pipeline-hazard model: natural vs optimised schedule for --nh
          (--export DIR writes the schedule ROMs)
  sim     Monte-Carlo FER/BER simulation
  tsearch trapping-set search: grow small error clusters shaped like trapping
          sets and check the decoder clears each on its own
          (--min-size --max-size --trials --ts-seed; see floor.hpp)
  chains  importance sampling of dual-diagonal parity-chain trapping sets
          (--points --k-min --k-max --frames; see floor.hpp)
  replay  re-run one sim frame (--point P --frame F [--sim-seed S]) and show
          the residual errors, unsatisfied checks and per-iteration trajectory
  vectors testbench vectors (--out DIR); see FORMAT.txt written there

code options (used when --code is not given)
  --code FILE          load a code saved by 'build'
  --info-bytes N       information bytes                       [16528 = 16384 + 144]
  --cw-bytes N         codeword (page) size budget; parity is   [18352]
                       rounded down to a multiple of z
  --parity-bytes N     parity size budget (overrides --cw-bytes)
  --rate R             target code rate (overrides the above)
  --z N                circulant size                           [256]
  --dv N               info column weight                       [4]
  --seed N             construction seed                        [1]
  --no-min6            only avoid 4-cycles (faster build)

fixed-point decoder options
  --nh N               parallel CN lanes, must divide z         [64]
  --ch-bits N          channel LLR bits                         [5]
  --app-bits N         APP bits                                 [9]
  --c2v-bits N         C2V bits incl. sign                      [7]
  --norm N/S           normalised min-sum m*N>>S                [3/2 = 0.75]
  --offset N           use offset min-sum with offset N instead of --norm
  --iters N            max iterations, hard read                [30]
  --iters-soft N       max iterations, soft read (read-bits > 1) [50]
  --no-et              disable early termination
  --et RULE            early termination: sweep | flags | flags+check |
                       syndrome (oracle, not for hardware) [flags+check]
  --et-check-max K     flags+check: check when <= K layers unverified [4]
  --no-chain-fix       disable parity-chain post-processing after a failed decode
  --read-bits N        read-pattern bits: 1 = hard, 3 = soft     [1 bsc / 3 awgn]
  --llr-lut a,b,...    LLR per read pattern (2^read-bits values, pattern 0 =
                       strongest '0'); sim default: channel-matched LUT per
                       point, info default: linear +max..-max

sim options
  --decoder fixed|float                                         [fixed]
  --alpha A / --beta B float decoder normalisation / offset     [0.8 / 0]
  --channel bsc|awgn                                            [bsc]
  --points a,b,c       RBER values (bsc) or Eb/N0 dB (awgn)     [0.004,0.005,0.006]
                       (awgn --read-bits 0 = unquantised, float decoder only)
  --step S             awgn soft threshold spacing / sigma      [0.4]
  --hard-llr N         hard-read LUT {+N, -N}                   [2^(ch-1)-1]
  --matched-lut        use the channel-matched LUT per point instead of the
                       decoder default (sim, replay)
  --frames N           max frames per point                     [500]
  --log-failures FILE  append one CSV row per failed frame (reproducible
                       from sim_seed, frame and point)
  --progress SEC       status line on stderr every SEC seconds
  --errors N           stop point after N frame errors          [20]
  --threads N                                                   [hw]
  --sim-seed N                                                  [12345]
  --fclk MHz           clock for throughput estimate            [200]
  --sched natural|opt  decoder edge/group order (results are identical;
                       internal C2V index state follows the schedule) [natural]

vectors options (also: channel, decoder and pipeline options)
  --out DIR            output directory                         [vectors]
  --points a,b,...     channel points, 0 = noiseless            [bsc 0,0.003,0.006,0.0085
                                                                 awgn 0,4.4,4.2,4.0]
  --frames-per-point N                                          [1]
  --vec-seed N                                                  [1]
  --trace-iters N      iterations of memory traffic to dump, 0 = all [0]
  --sched natural|opt  (default opt for vectors)

pipeline options (sched, info, build --export, vectors)
  --latency N          last APP read issue -> first write issue [8]
  --w2r N              write issue -> earliest read that sees it [1]
  --qbufs N            Q buffers (groups in flight)              [2]
)";

struct Args {
  std::string cmd;
  std::map<std::string, std::string> kv;
  bool has(const std::string& k) const { return kv.count(k) > 0; }
  std::string str(const std::string& k, const std::string& d) const { return has(k) ? kv.at(k) : d; }
  long num(const std::string& k, long d) const { return has(k) ? std::stol(kv.at(k)) : d; }
  double real(const std::string& k, double d) const { return has(k) ? std::stod(kv.at(k)) : d; }
};

Args parse(int argc, char** argv) {
  Args a;
  if (argc < 2) throw std::runtime_error("missing command");
  a.cmd = argv[1];
  for (int i = 2; i < argc; ++i) {
    std::string k = argv[i];
    if (k.rfind("--", 0) != 0) throw std::runtime_error("unexpected argument " + k);
    k = k.substr(2);
    if (i + 1 < argc && std::string(argv[i + 1]).rfind("--", 0) != 0) a.kv[k] = argv[++i];
    else a.kv[k] = "1";
  }
  return a;
}

QcCode get_code(const Args& a) {
  if (a.has("code")) return QcCode::load(a.str("code", ""));
  BuildParams p;
  p.info_bits = int(a.num("info-bytes", 16528) * 8);
  p.z = int(a.num("z", 256));
  p.dv = int(a.num("dv", 4));
  p.seed = uint64_t(a.num("seed", 1));
  p.minimize6 = !a.has("no-min6");
  if (a.has("rate")) {
    const double R = a.real("rate", 0.9);
    const double par = p.info_bits * (1.0 / R - 1.0);
    p.parity_bits = int(std::lround(par / p.z)) * p.z;
  } else if (a.has("parity-bytes")) {
    p.parity_bits = int(a.num("parity-bytes", 1824) * 8);
  } else {
    const long cw = a.num("cw-bytes", 18352) * 8;
    // Shortening means only info_bits of the info blocks are transmitted.
    p.parity_bits = int(cw - p.info_bits);
  }
  auto t0 = std::chrono::steady_clock::now();
  std::string log;
  QcCode q = QcCode::build(p, &log);
  double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  std::cerr << "built code in " << s << " s; " << log;
  return q;
}

FixedConfig get_fixed(const Args& a) {
  FixedConfig c;
  c.nh = int(a.num("nh", 64));
  c.ch_bits = int(a.num("ch-bits", 5));
  c.app_bits = int(a.num("app-bits", 9));
  c.c2v_bits = int(a.num("c2v-bits", 7));
  if (a.has("offset")) {
    c.norm_num = 0;
    c.offset = int(a.num("offset", 1));
  } else if (a.has("norm")) {
    const std::string n = a.str("norm", "");
    const auto pos = n.find('/');
    if (pos == std::string::npos) throw std::runtime_error("--norm expects N/S");
    c.norm_num = std::stoi(n.substr(0, pos));
    c.norm_shift = std::stoi(n.substr(pos + 1));
  }
  c.max_iter = int(a.num("iters", 30));
  c.max_iter_soft = int(a.num("iters-soft", 50));
  c.early_term = !a.has("no-et");
  const std::string et = a.str("et", "flags+check");
  if (et == "sweep") c.et_mode = EtMode::Sweep;
  else if (et == "flags") c.et_mode = EtMode::Flags;
  else if (et == "flags+check") c.et_mode = EtMode::FlagsCheck;
  else if (et == "syndrome") c.et_mode = EtMode::Syndrome;
  else throw std::runtime_error("--et expects sweep, flags, flags+check or syndrome");
  c.et_check_max = int(a.num("et-check-max", 4));
  c.chain_fix = !a.has("no-chain-fix");
  const bool awgn = a.str("channel", "bsc") == "awgn";
  c.read_bits = int(a.num("read-bits", a.num("soft-bits", awgn ? 3 : 1)));
  if (a.has("llr-lut")) c.llr_lut = parse_llr_lut(a.str("llr-lut", ""));
  else if (a.has("hard-llr") && c.read_bits == 1) c.llr_lut = {int(a.num("hard-llr", 0)), -int(a.num("hard-llr", 0))};
  return c;
}

PipeParams get_pipe(const Args& a, int nh) {
  PipeParams p;
  p.nh = nh;
  p.latency = int(a.num("latency", 8));
  p.w2r = int(a.num("w2r", 1));
  p.qbufs = int(a.num("qbufs", 2));
  return p;
}

void set_schedule(const Args& a, const QcCode& q, FixedConfig& c) {
  const std::string s = a.str("sched", "natural");
  if (s == "opt") c.schedule = optimize_schedule(q, get_pipe(a, c.nh));
  else if (s != "natural") throw std::runtime_error("--sched expects natural or opt");
}

std::vector<double> parse_list(const std::string& s) {
  std::vector<double> v;
  std::stringstream ss(s);
  std::string tok;
  while (std::getline(ss, tok, ',')) v.push_back(std::stod(tok));
  return v;
}

int cmd_info(const Args& a) {
  QcCode q = get_code(a);
  std::cout << q.summary();
  auto t0 = std::chrono::steady_clock::now();
  CycleStats cs = q.count_cycles();
  double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  std::cout << "  girth / short cycles : zero-weight base 4-cycles " << cs.cycles4 << ", 6-cycles " << cs.cycles6
            << "  (x" << q.z << " in the lifted graph; " << s << " s)\n";
  FixedConfig f = get_fixed(a);
  if (f.llr_lut.empty()) f.llr_lut = default_llr_lut(f.read_bits, f.ch_bits);
  check_llr_lut(f.read_bits, f.ch_bits, f.llr_lut);
  std::cout << "  input LLR LUT        : " << f.read_bits << "-bit read [";
  for (size_t i = 0; i < f.llr_lut.size(); ++i) std::cout << (i ? "," : "") << f.llr_lut[i];
  std::cout << "]\n";
  const PipeParams pp = get_pipe(a, f.nh);
  const PipeStats ps = simulate_pipeline(q, optimize_schedule(q, pp), pp);
  std::cout << hw_report(q, f, a.real("fclk", 200), a.real("avg-iter", 3.0), pp.latency, &ps);
  std::cout << fpga7_report(q, f, pp.qbufs);
  return 0;
}

int cmd_vectors(const Args& a) {
  QcCode q = get_code(a);
  VectorConfig vc;
  vc.dec = get_fixed(a);
  const bool awgn = a.str("channel", "bsc") == "awgn";
  vc.chan.kind = awgn ? ChannelConfig::AWGN : ChannelConfig::BSC;
  vc.chan.step_sigma = a.real("step", 0.4);
  vc.points = parse_list(a.str("points", awgn ? "0,4.4,4.2,4.0" : "0,0.003,0.006,0.0085"));
  vc.frames_per_point = int(a.num("frames-per-point", 1));
  vc.seed = uint64_t(a.num("vec-seed", 1));
  vc.trace_iters = int(a.num("trace-iters", 0));
  vc.plant_chain = int(a.num("plant-chain", 0));
  vc.plant_kb_chain = int(a.num("plant-kb-chain", 0));
  vc.pipe = get_pipe(a, vc.dec.nh);
  const bool opt = a.str("sched", "opt") == "opt";
  if (!opt && a.str("sched", "opt") != "natural") throw std::runtime_error("--sched expects natural or opt");
  vc.dec.schedule = opt ? optimize_schedule(q, vc.pipe) : Schedule::natural(q, vc.dec.nh);
  const std::string out = a.str("out", "vectors");
  std::cout << q.summary();
  std::cout << write_test_vectors(q, vc, out);
  std::cout << "wrote vectors, code tables and the nh=" << vc.dec.nh << " " << (opt ? "optimised" : "natural")
            << " schedule to " << out << "\n";
  return 0;
}

int cmd_sched(const Args& a) {
  QcCode q = get_code(a);
  const PipeParams pp = get_pipe(a, int(a.num("nh", 64)));
  const int G = q.z / pp.nh;
  std::cout << "pipeline: Nh=" << pp.nh << " G=" << G << " latency=" << pp.latency << " w2r=" << pp.w2r
            << " qbufs=" << pp.qbufs << "\n";
  auto row = [&](const char* name, const Schedule& s, PipeParams p) {
    std::vector<PipeEvent> tr;
    const PipeStats st = simulate_pipeline(q, s, p, &tr);
    std::printf("  %-28s %7ld cycles/it  (+%5ld stall cycles, %5ld stalled reads)  trace check: %s\n", name,
                st.cycles_per_iter, st.stalls_per_iter, st.stalled_reads,
                check_trace(tr, p) ? "FAIL" : "ok");
    return st;
  };
  PipeParams drained = pp;
  drained.overlap = false;
  PipeParams unchecked = pp;
  unchecked.enforce = false;
  row("natural, layers drained", Schedule(), drained);
  row("natural, overlapped", Schedule(), pp);
  {
    std::vector<PipeEvent> tr;
    simulate_pipeline(q, Schedule(), unchecked, &tr);
    std::printf("  %-28s %7s             %ld reads in 4 simulated iterations would see stale APP data\n", "natural, no stall logic", "",
                check_trace(tr, unchecked));
  }
  std::string log;
  const Schedule opt = optimize_schedule(q, pp, &log);
  const PipeStats st = row("optimised, overlapped", opt, pp);
  {
    std::vector<PipeEvent> tr;
    simulate_pipeline(q, opt, unchecked, &tr);
    std::printf("  %-28s %7s             %ld reads in 4 simulated iterations would see stale APP data\n", "optimised, no stall logic", "",
                check_trace(tr, unchecked));
  }
  const int margin = hazard_free_latency(q, opt, pp);
  if (margin >= 0) std::printf("optimised schedule needs no stall logic for pipeline latency <= %d\n", margin);
  else std::printf("optimised schedule needs stall logic at every latency\n");
  std::cout << "optimiser: " << log;
  std::printf("ideal %ld cycles/iteration; optimised schedule is %.2f%% above ideal\n", st.ideal_per_iter,
              100.0 * (st.cycles_per_iter - st.ideal_per_iter) / st.ideal_per_iter);
  if (a.has("export")) {
    export_schedule(q, opt, pp, st, a.str("export", "rtl_gen"));
    std::cout << "exported schedule ROMs for nh=" << pp.nh << " to " << a.str("export", "") << "\n";
  }
  return 0;
}

int cmd_build(const Args& a) {
  QcCode q = get_code(a);
  const std::string out = a.str("out", "code.qc");
  q.save(out);
  std::cout << q.summary() << "saved " << out << "\n";
  if (a.has("export")) {
    q.export_rtl(a.str("export", "rtl_gen"));
    const PipeParams pp = get_pipe(a, int(a.num("nh", 64)));
    const Schedule s = optimize_schedule(q, pp);
    const PipeStats st = simulate_pipeline(q, s, pp);
    export_schedule(q, s, pp, st, a.str("export", "rtl_gen"));
    std::cout << "exported RTL tables and nh=" << pp.nh << " schedule (" << st.summary() << ") to "
              << a.str("export", "") << "\n";
  }
  return 0;
}

ChannelConfig get_channel(const Args& a, const FixedConfig& f) {
  ChannelConfig cc;
  cc.kind = a.str("channel", "bsc") == "awgn" ? ChannelConfig::AWGN : ChannelConfig::BSC;
  cc.ch_bits = f.ch_bits;
  cc.hard_llr = int(a.num("hard-llr", 0));
  cc.read_bits = f.read_bits;
  cc.step_sigma = a.real("step", 0.4);
  cc.llr_scale = a.real("llr-scale", 0.0);
  return cc;
}

// One simulated frame, identical in sim and replay: random info, encode,
// channel. Reproducible from (sim_seed, frame f, point pt).
void make_frame(const QcCode& q, const Encoder& enc, const Channel& ch, double pt, uint64_t sim_seed, long long f,
                std::vector<uint8_t>& info, std::vector<uint8_t>& cw, std::vector<uint8_t>& tx, uint8_t* rd,
                double* ld) {
  std::mt19937_64 rng(sim_seed ^ (uint64_t(f) * 0x9E3779B97F4A7C15ull) ^ uint64_t(std::llround(pt * 1e6)));
  info.resize(q.info_bits);
  for (auto& b : info) b = rng() & 1;
  cw = enc.encode(info);
  tx = to_tx(q, cw);
  ch.transmit(tx.data(), q.n_tx(), rng, rd, ld);
}

// Re-run one frame of a sim run (same --sim-seed, --frame and --point) and
// show where it went wrong: residual error bits, unsatisfied checks and the
// per-iteration trajectory.
int cmd_replay(const Args& a) {
  QcCode q = get_code(a);
  FixedConfig fcfg = get_fixed(a);
  set_schedule(a, q, fcfg);
  const ChannelConfig cc = get_channel(a, fcfg);
  if (!a.has("point") || !a.has("frame")) throw std::runtime_error("replay needs --point and --frame");
  const double pt = a.real("point", 0);
  const long long f = a.num("frame", 0);
  const uint64_t sim_seed = uint64_t(a.num("sim-seed", 12345));
  Channel ch(cc, pt, q.rate());
  if (fcfg.llr_lut.empty() && a.has("matched-lut")) fcfg.llr_lut = ch.matched_lut();  // as sim does
  Encoder enc(q);
  std::vector<uint8_t> info, cw, tx, rd(q.n_tx()), hard;
  make_frame(q, enc, ch, pt, sim_seed, f, info, cw, tx, rd.data(), nullptr);
  long raw = 0;
  for (int i = 0; i < q.n_tx(); ++i) raw += (rd[i] >> (cc.read_bits - 1)) != tx[i];
  std::printf("frame %lld at %s, sim_seed %llu: %ld raw hard-read errors\n", f, ch.describe().c_str(),
              (unsigned long long)sim_seed, raw);

  // Column weights and checks per bit, for classifying residual errors.
  std::vector<int> colw(q.nb, 0);
  for (const auto& L : q.layers)
    for (const Edge& e : L) ++colw[e.col];
  auto unsat_rows = [&](const std::vector<uint8_t>& h) {
    std::vector<std::pair<int, int>> rows;
    for (int l = 0; l < q.mb; ++l)
      for (int i = 0; i < q.z; ++i) {
        uint8_t s = 0;
        for (const Edge& e : q.layers[l]) s ^= h[size_t(e.col) * q.z + (i + e.shift) % q.z];
        if (s) rows.push_back({l, i});
      }
    return rows;
  };

  std::printf("%5s %8s %10s %8s %6s\n", "iter", "layers", "cw_errors", "unsat", "conv");
  DecodeResult r;
  for (int it = 1; it <= fcfg.iter_limit(); ++it) {
    FixedConfig c = fcfg;
    c.max_iter = c.max_iter_soft = it;
    FixedDecoder dec(q, c);
    r = dec.decode_read(rd.data(), hard);
    long cwe = 0;
    for (int p = 0; p < q.n_full(); ++p) cwe += hard[p] != cw[p];
    std::printf("%5d %8d %10ld %8ld %6d\n", it, r.layers, cwe, q.syndrome_weight(hard), int(r.converged));
    if (r.converged) break;
  }
  FixedDecoder dec(q, fcfg);
  r = dec.decode_read(rd.data(), hard);
  std::vector<int> errs;
  for (int p = 0; p < q.n_full(); ++p)
    if (hard[p] != cw[p]) errs.push_back(p);
  const auto rows = unsat_rows(hard);
  std::printf("final: %s after %d layers, %zu codeword bit errors, %zu unsatisfied checks\n",
              r.converged ? "converged" : "NOT converged", r.layers, errs.size(), rows.size());
  if (!errs.empty() && errs.size() <= 64) {
    std::printf("residual error pattern (a,b) = (%zu,%zu)\n", errs.size(), rows.size());
    std::printf("%8s %6s %6s %7s %4s %7s %6s %4s\n", "bit", "col", "offset", "kind", "dv", "unsat", "APP", "raw");
    for (int p : errs) {
      const int c = p / q.z, j = p % q.z;
      int nun = 0;
      for (const auto& rw : rows)
        for (const Edge& e : q.layers[rw.first])
          if (e.col == c && (rw.second + e.shift) % q.z == j) ++nun;
      const int t = q.full_to_tx(p);
      std::printf("%8d %6d %6d %7s %4d %7d %6d %4s\n", p, c, j, c < q.kb ? "info" : "parity", colw[c], nun,
                  dec.app_value(p), t < 0 ? "-" : ((rd[t] >> (cc.read_bits - 1)) != tx[t] ? "err" : "ok"));
    }
  }
  return 0;
}

int cmd_tsearch(const Args& a) {
  QcCode q = get_code(a);
  FixedConfig fcfg = get_fixed(a);
  set_schedule(a, q, fcfg);
  TsSearchParams p;
  p.min_size = int(a.num("min-size", 3));
  p.max_size = int(a.num("max-size", 12));
  p.trials_per_col = int(a.num("trials", 4));
  p.seed = uint64_t(a.num("ts-seed", 1));
  p.threads = int(a.num("threads", 0));
  std::printf("trapping-set search: %d block columns x %d trials, cluster sizes %d..%d, decoder max %d it\n", q.nb,
              p.trials_per_col, p.min_size, p.max_size, fcfg.iter_limit());
  const auto t0 = std::chrono::steady_clock::now();
  const TsSearchResult r = impulse_search(q, fcfg, p);
  std::cout << r.summary();
  std::printf("%.1f s\n", std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
  return 0;
}

int cmd_chains(const Args& a) {
  QcCode q = get_code(a);
  FixedConfig fcfg = get_fixed(a);
  set_schedule(a, q, fcfg);
  const auto points = parse_list(a.str("points", "0.004,0.006"));
  const int kmin = int(a.num("k-min", 2)), kmax = int(a.num("k-max", 7));
  const long frames = a.num("frames", 2000);
  std::printf("dual-diagonal parity chains: plant k consecutive weight-2 parity bits + BSC noise at p\n");
  for (double p : points) {
    const auto st = parity_chain_sampling(q, fcfg, p, kmin, kmax, frames, uint64_t(a.num("sim-seed", 12345)),
                                          int(a.num("threads", 0)));
    std::printf("p=%g\n   k   frames  failures  P(fail|k)   contribution to FER\n", p);
    for (const auto& s : st)
      std::printf("%4d %8ld %9ld %10.3e   %10.3e\n", s.k, s.frames, s.failures, s.p_fail(),
                  double(q.mb - s.k) * q.z * std::pow(p, s.k) * (1 - p) * (1 - p) * s.p_fail());
    std::printf("  parity-chain floor estimate: FER ~ %.3e\n", parity_chain_floor(q, st, p));
  }
  return 0;
}

int cmd_sim(const Args& a) {
  QcCode q = get_code(a);
  std::cout << q.summary();
  FixedConfig fcfg = get_fixed(a);
  set_schedule(a, q, fcfg);
  FloatConfig flcfg;
  flcfg.alpha = a.real("alpha", 0.8);
  flcfg.beta = a.real("beta", 0.0);
  flcfg.max_iter = fcfg.iter_limit();
  flcfg.early_term = fcfg.early_term;
  const bool use_float = a.str("decoder", "fixed") == "float";

  const ChannelConfig cc = get_channel(a, fcfg);

  const auto points = parse_list(a.str("points", cc.kind == ChannelConfig::BSC ? "0.004,0.005,0.006" : "4,4.25,4.5"));
  const long max_frames = a.num("frames", 500);
  const long max_errors = a.num("errors", 20);
  const int nthreads = int(a.num("threads", std::max(1u, std::thread::hardware_concurrency())));
  const uint64_t sim_seed = uint64_t(a.num("sim-seed", 12345));

  // LUT: --llr-lut, or the decoder default (fixed, as a real controller
  // would use); --matched-lut recomputes the channel-matched LUT per point.
  const bool matched = a.has("matched-lut");
  if (!matched && fcfg.llr_lut.empty()) fcfg.llr_lut = default_llr_lut(std::max(1, fcfg.read_bits), fcfg.ch_bits);
  const bool fixed_lut = !matched;
  if (!use_float && cc.read_bits == 0) throw std::runtime_error("fixed decoder needs --read-bits >= 1");
  if (!use_float && fixed_lut) check_llr_lut(fcfg.read_bits, fcfg.ch_bits, fcfg.llr_lut);
  if (use_float) {
    std::cout << "decoder: float layered min-sum, " << (flcfg.beta > 0 ? "offset beta=" : "normalised alpha=")
              << (flcfg.beta > 0 ? flcfg.beta : flcfg.alpha) << ", max_iter " << flcfg.max_iter << "\n";
  } else {
    std::cout << "decoder: fixed nh=" << fcfg.nh << " ch/app/c2v bits=" << fcfg.ch_bits << "/" << fcfg.app_bits << "/"
              << fcfg.c2v_bits << " "
              << (fcfg.norm_num ? "norm " + std::to_string(fcfg.norm_num) + "/2^" + std::to_string(fcfg.norm_shift)
                                : "offset " + std::to_string(fcfg.offset))
              << ", max_iter " << fcfg.iter_limit() << ", " << fcfg.read_bits << "-bit read, LUT ";
    if (fixed_lut) {
      std::cout << "[";
      for (size_t i = 0; i < fcfg.llr_lut.size(); ++i) std::cout << (i ? "," : "") << fcfg.llr_lut[i];
      std::cout << "] (fixed)\n";
    } else {
      std::cout << "channel-matched per point\n";
    }
  }
  // cost_it: read-port cycles per frame (layers, ET check passes and their
  // drains) in units of one ideal iteration; equals avg_it except for flags+check.
  const int pipe_lat = int(a.num("latency", 8));
  const double iter_cycles = double(q.edges() / q.z) * (q.z / fcfg.nh);
  // Failure log: one CSV row per frame that failed (info bit errors or no
  // convergence). Frames are reproducible from (sim_seed, frame, point).
  std::unique_ptr<std::ofstream> flog;
  std::mutex flog_mu;
  if (a.has("log-failures")) {
    const std::string path = a.str("log-failures", "failures.csv");
    const bool fresh = !std::ifstream(path).good();
    flog = std::make_unique<std::ofstream>(path, std::ios::app);
    if (!*flog) throw std::runtime_error("cannot open " + path);
    if (fresh)
      *flog << "point,frame,sim_seed,raw_errors,info_bit_errors,cw_bit_errors,unsat_checks,converged,layers\n";
  }
  const double progress_s = a.real("progress", 0.0);
  std::printf("%-10s %8s %6s %10s %10s %8s %8s %6s %6s  %s\n", "point", "frames", "fe", "FER", "BER(info)", "avg_it",
              "cost_it", "undet", "fail", "channel");

  for (double pt : points) {
    Channel ch(cc, pt, q.rate());
    FixedConfig pcfg = fcfg;
    if (!use_float && !fixed_lut) pcfg.llr_lut = ch.matched_lut();
    // 64-bit counters: long is 32 bits on Windows and long runs overflow it.
    std::atomic<long long> next{0}, frames{0}, fe{0}, bit_err{0}, undet{0}, nfail{0}, layers{0}, cycles{0};
    std::atomic<bool> stop{false};
    auto worker = [&]() {
      Encoder enc(q);
      std::unique_ptr<FixedDecoder> fdec;
      std::unique_ptr<FloatDecoder> fldec;
      if (use_float) fldec = std::make_unique<FloatDecoder>(q, flcfg);
      else fdec = std::make_unique<FixedDecoder>(q, pcfg);
      std::vector<uint8_t> info(q.info_bits), hard, cw, tx;
      std::vector<uint8_t> rd(q.n_tx());
      std::vector<double> ld(q.n_tx());
      while (!stop) {
        const long long f = next++;
        if (f >= max_frames) break;
        make_frame(q, enc, ch, pt, sim_seed, f, info, cw, tx, use_float ? nullptr : rd.data(),
                   use_float ? ld.data() : nullptr);
        DecodeResult r;
        if (use_float) r = fldec->decode(ld.data(), hard);
        else r = fdec->decode_read(rd.data(), hard);
        long be = 0;
        for (int i = 0; i < q.info_bits; ++i) be += hard[i] != info[i];
        if (flog && (be || !r.converged)) {
          long raw = 0, cwe = 0;
          for (int i = 0; i < q.n_tx(); ++i)
            raw += use_float ? (ld[i] < 0) != tx[i] : (rd[i] >> (cc.read_bits - 1)) != tx[i];
          for (int p = 0; p < q.n_full(); ++p) cwe += hard[p] != cw[p];
          const long unsat = q.syndrome_weight(hard);
          std::lock_guard<std::mutex> lk(flog_mu);
          *flog << pt << "," << f << "," << sim_seed << "," << raw << "," << be << "," << cwe << "," << unsat << ","
                << (r.converged ? 1 : 0) << "," << r.layers << "\n";
          flog->flush();
        }
        if (!r.converged) ++nfail;
        if (be) {
          ++fe;
          bit_err += be;
          if (r.converged) ++undet;
        }
        layers += r.layers;
        cycles += r.cycles(q, fcfg.nh, pipe_lat);
        ++frames;
        if (fe >= max_errors) stop = true;
      }
    };
    std::vector<std::thread> th;
    for (int i = 0; i < nthreads; ++i) th.emplace_back(worker);
    // Optional progress line on stderr every progress_s seconds.
    std::mutex pmu;
    std::condition_variable pcv;
    bool workers_done = false;
    std::thread prog;
    if (progress_s > 0)
      prog = std::thread([&]() {
        const auto t0 = std::chrono::steady_clock::now();
        std::unique_lock<std::mutex> lk(pmu);
        while (!pcv.wait_for(lk, std::chrono::duration<double>(progress_s), [&] { return workers_done; })) {
          const double el = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
          const long long nfr = frames;
          std::fprintf(stderr, "  [%g] %lld/%lld frames, %lld frame errors, %.0f s, %.1f frames/s\n", pt, nfr,
                       (long long)max_frames, (long long)fe, el, nfr / el);
        }
      });
    for (auto& t : th) t.join();
    if (prog.joinable()) {
      {
        std::lock_guard<std::mutex> lk(pmu);
        workers_done = true;
      }
      pcv.notify_all();
      prog.join();
    }
    const double nf = double(frames);
    std::printf("%-10g %8lld %6lld %10.3e %10.3e %8.2f %8.2f %6lld %6lld  %s\n", pt, (long long)frames,
                (long long)fe, fe / nf, bit_err / (nf * q.info_bits), layers / (nf * q.mb), cycles / (nf * iter_cycles),
                (long long)undet, (long long)nfail, ch.describe().c_str());
    std::fflush(stdout);
  }
  if (!use_float) std::cout << "\n" << hw_report(q, fcfg, a.real("fclk", 200), a.real("avg-iter", 3.0));
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    if (argc < 2 || std::string(argv[1]) == "-h" || std::string(argv[1]) == "--help") {
      std::cout << kUsage;
      return argc < 2;
    }
    Args a = parse(argc, argv);
    if (a.cmd == "build") return cmd_build(a);
    if (a.cmd == "info") return cmd_info(a);
    if (a.cmd == "sched") return cmd_sched(a);
    if (a.cmd == "vectors") return cmd_vectors(a);
    if (a.cmd == "sim") return cmd_sim(a);
    if (a.cmd == "replay") return cmd_replay(a);
    if (a.cmd == "tsearch") return cmd_tsearch(a);
    if (a.cmd == "chains") return cmd_chains(a);
    std::cerr << kUsage;
    return 1;
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return 1;
  }
}
