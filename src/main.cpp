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
  --ch-bits N          channel LLR bits                         [4]
  --app-bits N         APP bits                                 [8]
  --c2v-bits N         C2V bits incl. sign                      [6]
  --norm N/S           normalised min-sum m*N>>S                [3/2 = 0.75]
  --offset N           use offset min-sum with offset N instead of --norm
  --iters N            max iterations                           [20]
  --no-et              disable early termination
  --et RULE            early termination: sweep | flags | flags+check |
                       syndrome (oracle, not for hardware) [flags+check]
  --et-check-max K     flags+check: check when <= K layers unverified [4]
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
  --step S             awgn soft threshold spacing / sigma      [0.5]
  --hard-llr N         bsc matched-LUT magnitude                [2^(ch-1)-1]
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
  c.ch_bits = int(a.num("ch-bits", 4));
  c.app_bits = int(a.num("app-bits", 8));
  c.c2v_bits = int(a.num("c2v-bits", 6));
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
  c.max_iter = int(a.num("iters", 20));
  c.early_term = !a.has("no-et");
  const std::string et = a.str("et", "flags+check");
  if (et == "sweep") c.et_mode = EtMode::Sweep;
  else if (et == "flags") c.et_mode = EtMode::Flags;
  else if (et == "flags+check") c.et_mode = EtMode::FlagsCheck;
  else if (et == "syndrome") c.et_mode = EtMode::Syndrome;
  else throw std::runtime_error("--et expects sweep, flags, flags+check or syndrome");
  c.et_check_max = int(a.num("et-check-max", 4));
  const bool awgn = a.str("channel", "bsc") == "awgn";
  c.read_bits = int(a.num("read-bits", a.num("soft-bits", awgn ? 3 : 1)));
  if (a.has("llr-lut")) c.llr_lut = parse_llr_lut(a.str("llr-lut", ""));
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
  vc.chan.step_sigma = a.real("step", 0.5);
  vc.points = parse_list(a.str("points", awgn ? "0,4.4,4.2,4.0" : "0,0.003,0.006,0.0085"));
  vc.frames_per_point = int(a.num("frames-per-point", 1));
  vc.seed = uint64_t(a.num("vec-seed", 1));
  vc.trace_iters = int(a.num("trace-iters", 0));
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

int cmd_sim(const Args& a) {
  QcCode q = get_code(a);
  std::cout << q.summary();
  FixedConfig fcfg = get_fixed(a);
  set_schedule(a, q, fcfg);
  FloatConfig flcfg;
  flcfg.alpha = a.real("alpha", 0.8);
  flcfg.beta = a.real("beta", 0.0);
  flcfg.max_iter = fcfg.max_iter;
  flcfg.early_term = fcfg.early_term;
  const bool use_float = a.str("decoder", "fixed") == "float";

  ChannelConfig cc;
  cc.kind = a.str("channel", "bsc") == "awgn" ? ChannelConfig::AWGN : ChannelConfig::BSC;
  cc.ch_bits = fcfg.ch_bits;
  cc.hard_llr = int(a.num("hard-llr", 0));
  cc.read_bits = fcfg.read_bits;
  cc.step_sigma = a.real("step", 0.5);
  cc.llr_scale = a.real("llr-scale", 0.0);

  const auto points = parse_list(a.str("points", cc.kind == ChannelConfig::BSC ? "0.004,0.005,0.006" : "4,4.25,4.5"));
  const long max_frames = a.num("frames", 500);
  const long max_errors = a.num("errors", 20);
  const int nthreads = int(a.num("threads", std::max(1u, std::thread::hardware_concurrency())));
  const uint64_t sim_seed = uint64_t(a.num("sim-seed", 12345));

  const bool fixed_lut = !fcfg.llr_lut.empty();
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
              << ", max_iter " << fcfg.max_iter << ", " << fcfg.read_bits << "-bit read, LUT ";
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
      std::vector<uint8_t> info(q.info_bits), hard;
      std::vector<uint8_t> rd(q.n_tx());
      std::vector<double> ld(q.n_tx());
      while (!stop) {
        const long long f = next++;
        if (f >= max_frames) break;
        std::mt19937_64 rng(sim_seed ^ (uint64_t(f) * 0x9E3779B97F4A7C15ull) ^ uint64_t(std::llround(pt * 1e6)));
        for (auto& b : info) b = rng() & 1;
        const auto cw = enc.encode(info);
        const auto tx = to_tx(q, cw);
        DecodeResult r;
        if (use_float) {
          ch.transmit(tx.data(), q.n_tx(), rng, nullptr, ld.data());
          r = fldec->decode(ld.data(), hard);
        } else {
          ch.transmit(tx.data(), q.n_tx(), rng, rd.data(), nullptr);
          r = fdec->decode_read(rd.data(), hard);
        }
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
    std::cerr << kUsage;
    return 1;
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return 1;
  }
}
