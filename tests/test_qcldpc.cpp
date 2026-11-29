// Self-checks for the C++ model. Plain asserts, no framework.
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <random>
#include <string>

#include "qcldpc/channel.hpp"
#include "qcldpc/code.hpp"
#include "qcldpc/decoder.hpp"
#include "qcldpc/encoder.hpp"
#include "qcldpc/fpga.hpp"
#include "qcldpc/schedule.hpp"
#include "qcldpc/vectors.hpp"

using namespace qcldpc;

static int g_fail = 0;
static const double SOFT_EBN0 = 4.0;  // small code: hard read ~57% FER, 3-bit soft 0/300
#define CHECK(cond)                                                     \
  do {                                                                  \
    if (!(cond)) {                                                      \
      std::printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);    \
      ++g_fail;                                                         \
    }                                                                   \
  } while (0)

static std::vector<uint8_t> rand_bits(int n, std::mt19937_64& rng) {
  std::vector<uint8_t> v(n);
  for (auto& b : v) b = rng() & 1;
  return v;
}

static QcCode small_code(int z = 64, int info = 2000, int parity = 8 * 64, uint64_t seed = 7, int dv = 3) {
  BuildParams p;
  p.info_bits = info;  // not a multiple of z -> exercises shortening
  p.parity_bits = parity;
  p.z = z;
  p.dv = dv;
  p.seed = seed;
  return QcCode::build(p);
}

static void test_encoder(const QcCode& q, int frames) {
  std::printf("encoder (z=%d, n_tx=%d): ", q.z, q.n_tx());
  std::mt19937_64 rng(1);
  Encoder enc(q);
  for (int f = 0; f < frames; ++f) {
    auto cw = enc.encode(rand_bits(q.info_bits, rng));
    CHECK(q.is_codeword(cw));
    for (int p = q.info_bits; p < q.kb * q.z; ++p) CHECK(cw[p] == 0);
  }
  // Linearity sanity: the all-zero info gives the all-zero codeword.
  auto z = enc.encode(std::vector<uint8_t>(q.info_bits, 0));
  bool allz = true;
  for (auto b : z) allz &= b == 0;
  CHECK(allz);
  std::printf("ok\n");
}

static void test_save_load(const QcCode& q) {
  std::printf("save/load round-trip: ");
  auto path = std::filesystem::temp_directory_path() / "qcldpc_test_code.qc";
  q.save(path.string());
  QcCode r = QcCode::load(path.string());
  CHECK(r.z == q.z && r.mb == q.mb && r.kb == q.kb && r.info_bits == q.info_bits);
  bool same = r.layers.size() == q.layers.size();
  for (size_t l = 0; same && l < q.layers.size(); ++l) {
    same &= r.layers[l].size() == q.layers[l].size();
    for (size_t e = 0; same && e < q.layers[l].size(); ++e)
      same &= r.layers[l][e].col == q.layers[l][e].col && r.layers[l][e].shift == q.layers[l][e].shift;
  }
  CHECK(same);
  std::filesystem::remove(path);
  std::printf("ok\n");
}

static void test_no_4cycles(const QcCode& q) {
  std::printf("girth >= 6: ");
  auto cs = q.count_cycles();
  CHECK(cs.cycles4 == 0);
  std::printf("ok (base 6-cycles: %ld)\n", cs.cycles6);
}

static void test_noiseless(const QcCode& q) {
  std::printf("noiseless decode terminates after 1 iteration: ");
  std::mt19937_64 rng(2);
  Encoder enc(q);
  auto cw = enc.encode(rand_bits(q.info_bits, rng));
  auto tx = to_tx(q, cw);
  std::vector<int8_t> llr(q.n_tx());
  for (int i = 0; i < q.n_tx(); ++i) llr[i] = tx[i] ? -7 : 7;
  std::vector<uint8_t> hard;
  for (EtMode m : {EtMode::Sweep, EtMode::Flags, EtMode::FlagsCheck}) {
    FixedConfig cfg;
    cfg.nh = 8;
    cfg.et_mode = m;
    FixedDecoder dec(q, cfg);
    auto r = dec.decode(llr.data(), hard);
    CHECK(r.converged);
    // One sweep; flags+check may stop earlier once few layers remain unverified.
    if (m == EtMode::FlagsCheck) CHECK(r.layers <= q.mb);
    else CHECK(r.layers == q.mb);
    CHECK(hard == cw);
  }
  CHECK(hard == cw);
  std::printf("ok\n");
}

// The core architectural claim: results are bit-identical for every Nh.
static void test_nh_invariance(const QcCode& q, double p, int frames) {
  std::printf("Nh invariance (z=%d, BSC p=%g): ", q.z, p);
  std::mt19937_64 rng(3);
  Encoder enc(q);
  ChannelConfig cc;
  Channel ch(cc, p, q.rate());
  std::vector<int> nhs;
  for (int n = 1; n <= q.z; n *= 2)
    if (q.z % n == 0) nhs.push_back(n);
  int conv = 0;
  for (int f = 0; f < frames; ++f) {
    auto cw = enc.encode(rand_bits(q.info_bits, rng));
    auto tx = to_tx(q, cw);
    std::vector<uint8_t> rd(q.n_tx());
    ch.transmit(tx.data(), q.n_tx(), rng, rd.data(), nullptr);
    std::vector<uint8_t> ref_hard;
    DecodeResult ref;
    for (size_t k = 0; k < nhs.size(); ++k) {
      FixedConfig cfg;
      cfg.nh = nhs[k];
      cfg.max_iter = 10;
      FixedDecoder dec(q, cfg);
      std::vector<uint8_t> hard;
      auto r = dec.decode_read(rd.data(), hard);
      if (k == 0) {
        ref = r, ref_hard = hard;
        conv += r.converged;
      } else {
        CHECK(r.layers == ref.layers && r.converged == ref.converged);
        CHECK(hard == ref_hard);
      }
    }
    // Early termination is exact: converged => valid codeword.
    if (ref.converged) CHECK(q.is_codeword(ref_hard));
  }
  std::printf("ok (%zu Nh values, %d/%d frames converged)\n", nhs.size(), conv, frames);
}

static void test_corrects(const QcCode& q, double p, int frames, bool fixed) {
  std::printf("%s decoder corrects BSC p=%g: ", fixed ? "fixed" : "float", p);
  std::mt19937_64 rng(4);
  Encoder enc(q);
  ChannelConfig cc;
  Channel ch(cc, p, q.rate());
  FixedConfig fc;
  fc.nh = 16;
  FloatConfig flc;
  FixedDecoder fd(q, fc);
  FloatDecoder fl(q, flc);
  int ok = 0;
  long raw = 0;
  for (int f = 0; f < frames; ++f) {
    auto cw = enc.encode(rand_bits(q.info_bits, rng));
    auto tx = to_tx(q, cw);
    std::vector<uint8_t> rd(q.n_tx());
    std::vector<double> ld(q.n_tx());
    ch.transmit(tx.data(), q.n_tx(), rng, rd.data(), ld.data());
    for (int i = 0; i < q.n_tx(); ++i) raw += rd[i] != tx[i];
    std::vector<uint8_t> hard;
    auto r = fixed ? fd.decode_read(rd.data(), hard) : fl.decode(ld.data(), hard);
    ok += r.converged && hard == cw;
  }
  CHECK(raw > 0);
  CHECK(ok == frames);
  std::printf("ok (%d/%d, %ld raw errors)\n", ok, frames, raw);
}

template <class F>
static bool throws(F f) {
  try {
    f();
  } catch (const std::exception&) {
    return true;
  }
  return false;
}

// Read-pattern front end: LUT defaults, validation, and that decode_read is
// exactly decode() on LUT-mapped LLRs for arbitrary (asymmetric, erasure) LUTs.
static void test_llr_lut(const QcCode& q) {
  std::printf("LLR LUT front end: ");
  CHECK(default_llr_lut(1, 4) == std::vector<int>({7, -7}));
  CHECK(default_llr_lut(3, 4) == std::vector<int>({7, 5, 3, 1, -1, -3, -5, -7}));
  CHECK(parse_llr_lut("3,-2,0") == std::vector<int>({3, -2, 0}));
  CHECK(default_llr_lut(3, 5) == std::vector<int>({15, 10, 6, 2, -2, -6, -10, -15}));  // tuned, default widths
  {  // iteration limit follows the read mode
    FixedConfig hard, soft;
    soft.read_bits = 3;
    CHECK(hard.iter_limit() == hard.max_iter && soft.iter_limit() == soft.max_iter_soft);
    CHECK(hard.max_iter == 30 && soft.max_iter_soft == 50);
  }
  FixedConfig bad;
  bad.ch_bits = 4;
  bad.app_bits = 8;
  bad.c2v_bits = 6;
  bad.read_bits = 3;
  bad.llr_lut = {7, -7};
  CHECK(throws([&] { FixedDecoder d(q, bad); }));    // wrong size
  bad.llr_lut = {8, 5, 3, 1, -1, -3, -5, -7};
  CHECK(throws([&] { FixedDecoder d(q, bad); }));    // exceeds ch_bits=4
  bad.read_bits = 5;
  bad.llr_lut.clear();
  CHECK(throws([&] { FixedDecoder d(q, bad); }));    // read_bits range

  std::mt19937_64 rng(11);
  Encoder enc(q);
  ChannelConfig cc;
  cc.kind = ChannelConfig::AWGN;
  cc.read_bits = 3;
  Channel ch(cc, 3.0, q.rate());
  auto tx = to_tx(q, enc.encode(rand_bits(q.info_bits, rng)));
  std::vector<uint8_t> rd(q.n_tx());
  ch.transmit(tx.data(), q.n_tx(), rng, rd.data(), nullptr);
  for (int i = 0; i < q.n_tx(); ++i) CHECK(rd[i] < 8);

  FixedConfig cfg;
  cfg.nh = 16;
  cfg.read_bits = 3;
  cfg.llr_lut = {6, 4, 2, 0, -1, -2, -5, -7};  // asymmetric, with an erasure level
  FixedDecoder a(q, cfg), b(q, cfg);
  std::vector<int8_t> llr(q.n_tx());
  for (int i = 0; i < q.n_tx(); ++i) llr[i] = int8_t(cfg.llr_lut[rd[i]]);
  std::vector<uint8_t> ha, hb;
  auto ra = a.decode_read(rd.data(), ha);
  auto rb = b.decode(llr.data(), hb);
  CHECK(ra.layers == rb.layers && ra.converged == rb.converged && ha == hb);

  // A device encoding that is a permutation of the levels (hard bit + 2 bits of
  // weakness) decodes identically once the LUT is permuted the same way.
  auto hbsb = [](int p) { return p < 4 ? p : 4 | (7 - p); };
  std::vector<uint8_t> rd2(q.n_tx());
  std::vector<int> lut2(8);
  for (int p = 0; p < 8; ++p) lut2[hbsb(p)] = cfg.llr_lut[p];
  for (int i = 0; i < q.n_tx(); ++i) rd2[i] = uint8_t(hbsb(rd[i]));
  a.set_llr_lut(lut2);
  std::vector<uint8_t> hc;
  auto rc = a.decode_read(rd2.data(), hc);
  CHECK(rc.layers == ra.layers && hc == ha);

  std::vector<uint8_t> big(q.n_tx(), 8);
  CHECK(throws([&] { a.decode_read(big.data(), hc); }));  // pattern out of range
  std::printf("ok\n");
}

// 3-bit soft read with the channel-matched LUT corrects frames that a hard read
// of the same channel (same noise) does not.
static void test_soft_read(const QcCode& q, double ebn0, int frames) {
  std::printf("3-bit soft vs hard read (AWGN %g dB): ", ebn0);
  Encoder enc(q);
  int ok_soft = 0, ok_hard = 0;
  for (int k : {1, 3}) {
    ChannelConfig cc;
    cc.kind = ChannelConfig::AWGN;
    cc.read_bits = k;
    Channel ch(cc, ebn0, q.rate());
    FixedConfig fc;
    fc.nh = 16;
    fc.read_bits = k;
    fc.llr_lut = ch.matched_lut();
    FixedDecoder dec(q, fc);
    std::mt19937_64 rng(5);
    for (int f = 0; f < frames; ++f) {
      auto cw = enc.encode(rand_bits(q.info_bits, rng));
      auto tx = to_tx(q, cw);
      std::vector<uint8_t> rd(q.n_tx()), hard;
      ch.transmit(tx.data(), q.n_tx(), rng, rd.data(), nullptr);
      auto r = dec.decode_read(rd.data(), hard);
      (k == 1 ? ok_hard : ok_soft) += r.converged && hard == cw;
    }
  }
  CHECK(ok_soft == frames);
  CHECK(ok_hard < ok_soft);
  std::printf("ok (soft %d/%d, hard %d/%d)\n", ok_soft, frames, ok_hard, frames);
}

// Edge and group order change nothing in the decoder output (see schedule.hpp).
static void test_schedule_invariance(const QcCode& q, int nh, double p, int frames) {
  std::printf("schedule invariance (nh=%d, BSC p=%g): ", nh, p);
  std::mt19937_64 rng(21);
  const int G = q.z / nh;
  PipeParams pp;
  pp.nh = nh;
  Schedule rnd = Schedule::natural(q, nh);
  for (int l = 0; l < q.mb; ++l) {
    std::shuffle(rnd.order[l].begin(), rnd.order[l].end(), rng);
    rnd.group_start[l] = int(rng() % G);
  }
  const Schedule scheds[] = {Schedule(), optimize_schedule(q, pp), rnd};
  Encoder enc(q);
  ChannelConfig cc;
  Channel ch(cc, p, q.rate());
  for (int f = 0; f < frames; ++f) {
    auto tx = to_tx(q, enc.encode(rand_bits(q.info_bits, rng)));
    std::vector<uint8_t> rd(q.n_tx());
    ch.transmit(tx.data(), q.n_tx(), rng, rd.data(), nullptr);
    std::vector<uint8_t> ref_hard;
    DecodeResult ref;
    for (int k = 0; k < 3; ++k) {
      FixedConfig cfg;
      cfg.nh = nh;
      cfg.max_iter = 10;
      cfg.schedule = scheds[k];
      FixedDecoder dec(q, cfg);
      std::vector<uint8_t> hard;
      auto r = dec.decode_read(rd.data(), hard);
      if (k == 0) ref = r, ref_hard = hard;
      else CHECK(r.layers == ref.layers && r.converged == ref.converged && hard == ref_hard);
    }
  }
  FixedConfig wrong;
  wrong.nh = nh * 2;
  wrong.schedule = scheds[1];
  CHECK(throws([&] { FixedDecoder d(q, wrong); }));  // schedule built for another nh
  std::printf("ok\n");
}

// Pipeline model: drained timing matches the closed form, overlap is never
// slower, the independent trace check agrees with the simulator, and the
// optimised schedule is no worse than natural.
static void test_pipeline(const QcCode& q, int nh, bool expect_stall_free) {
  std::printf("pipeline model (nh=%d): ", nh);
  const int G = q.z / nh;
  PipeParams p;
  p.nh = nh;
  PipeParams dr = p;
  dr.overlap = false;
  long closed = 0;
  for (const auto& l : q.layers) closed += long(l.size()) * G + long(l.size()) + p.latency + p.w2r - 2;
  const PipeStats sd = simulate_pipeline(q, Schedule(), dr);
  CHECK(sd.cycles_per_iter == closed);
  CHECK(sd.periodic);

  std::vector<PipeEvent> tr;
  const PipeStats sn = simulate_pipeline(q, Schedule(), p, &tr);
  CHECK(sn.periodic);
  CHECK(sn.cycles_per_iter >= sn.ideal_per_iter && sn.cycles_per_iter <= sd.cycles_per_iter);
  CHECK(sn.cycles_per_iter == sn.ideal_per_iter + sn.stalls_per_iter);
  CHECK(check_trace(tr, p) == 0);

  PipeParams un = p;
  un.enforce = false;
  tr.clear();
  simulate_pipeline(q, Schedule(), un, &tr);
  const long stale = check_trace(tr, un);
  CHECK((stale > 0) == (sn.stalls_per_iter > 0));  // stalls exist exactly when hazards do

  const Schedule opt = optimize_schedule(q, p);
  tr.clear();
  const PipeStats so = simulate_pipeline(q, opt, p, &tr);
  CHECK(so.stalls_per_iter <= sn.stalls_per_iter);
  CHECK(check_trace(tr, p) == 0);
  if (expect_stall_free) {
    CHECK(so.stalls_per_iter == 0);
    tr.clear();
    simulate_pipeline(q, opt, un, &tr);
    CHECK(check_trace(tr, un) == 0);  // no stall logic needed
  }
  std::printf("ok (drained %ld, natural %ld (%ld stale reads without stalls), optimised %ld, ideal %ld)\n",
              sd.cycles_per_iter, sn.cycles_per_iter, stale, so.cycles_per_iter, so.ideal_per_iter);
}

// Parity-chain post-processing: a planted run of wrong dual-diagonal parity
// bits defeats min-sum on its own and is rescued exactly by chain_fix.
static void test_chain_fix(const QcCode& q) {
  std::printf("parity-chain post-processing: ");
  Encoder enc(q);
  std::mt19937_64 rng(41);
  int stuck = 0, rescued = 0, n = 0;
  for (int k = 5; k <= q.mb - 1; ++k)
    for (int start = 1; start + k - 1 <= q.mb - 1; ++start) {
      const auto cw = enc.encode(rand_bits(q.info_bits, rng));
      const auto tx = to_tx(q, cw);
      std::vector<uint8_t> rd(tx);
      const int off = int(rng() % q.z);
      for (int i = 0; i < k; ++i) rd[q.full_to_tx((q.kb + start + i) * q.z + off)] ^= 1;
      for (bool fix : {false, true}) {
        FixedConfig c;
        c.nh = 16;
        c.chain_fix = fix;
        FixedDecoder dec(q, c);
        std::vector<uint8_t> hard;
        const auto r = dec.decode_read(rd.data(), hard);
        if (!fix) stuck += !(r.converged && hard == cw);
        else {
          rescued += r.converged && hard == cw && r.chain_fix == 1;
          if (r.converged) CHECK(hard == cw);
        }
      }
      ++n;
    }
  CHECK(stuck > 0);       // min-sum alone gets stuck on these
  CHECK(rescued == stuck);  // and post-processing rescues every one
  std::printf("ok (%d planted chains of length >= 5: %d stuck without, all rescued with)\n", n, stuck);
}

// ---- test-vector replay -------------------------------------------------
// Reads the dumped files back with nothing but the documented formats.
static std::vector<std::vector<uint8_t>> read_mem(const std::string& path) {  // LSB-first bits per line
  std::vector<std::vector<uint8_t>> out;
  std::ifstream f(path);
  std::string line;
  while (std::getline(f, line)) {
    if (line.empty()) continue;
    std::vector<uint8_t> bits;
    for (int i = int(line.size()) - 1; i >= 0; --i) {
      const char c = line[i];
      const int v = c <= '9' ? c - '0' : c - 'a' + 10;
      for (int b = 0; b < 4; ++b) bits.push_back(uint8_t((v >> b) & 1));
    }
    out.push_back(bits);
  }
  return out;
}
static long field(const std::vector<uint8_t>& bits, int pos, int w, bool is_signed = false) {
  long v = 0;
  for (int i = 0; i < w; ++i) v |= long(pos + i < int(bits.size()) ? bits[pos + i] : 0) << i;
  if (is_signed && w > 0 && (v >> (w - 1)) & 1) v -= 1L << w;
  return v;
}
static long expect_param(const std::string& path, const std::string& name) {
  std::ifstream f(path);
  std::string line;
  while (std::getline(f, line))
    if (line.find(" " + name + " ") != std::string::npos) {
      const auto eq = line.find('=');
      std::string v = line.substr(eq + 1);
      const auto q = v.find('\'');
      if (q != std::string::npos) v = v.substr(q + 2);
      return std::stol(v);
    }
  return -1;
}
static int clog2i(long v) {
  int b = 0;
  while ((1L << b) < v) ++b;
  return b;
}

static void test_vectors(const QcCode& q, int nh, int plant_chain = 0) {
  std::printf("test-vector replay (nh=%d%s): ", nh, plant_chain ? ", planted parity chains" : "");
  namespace fs = std::filesystem;
  const std::string dir = (fs::temp_directory_path() / ("qcldpc_vec_test_" + std::to_string(nh))).string();
  fs::remove_all(dir);
  VectorConfig vc;
  vc.dec.nh = nh;
  vc.dec.max_iter = plant_chain ? 30 : 8;  // planted chains need the default budget to reach the fix
  vc.pipe.nh = nh;
  vc.dec.schedule = optimize_schedule(q, vc.pipe);
  vc.points = {0, 0.01, 0.05};  // noiseless, correctable, (likely) failing
  vc.plant_chain = plant_chain;
  write_test_vectors(q, vc, dir);

  const int G = q.z / nh, app_bits = vc.dec.app_bits, app_max = (1 << (app_bits - 1)) - 1;
  const int waddr = clog2i(long(q.nb) * G), magb = vc.dec.c2v_bits - 1, widx = clog2i(q.max_row_degree());
  const int rec = 2 * magb + widx + 1;
  const int wcol = std::max(1, clog2i(q.nb)), wsh = std::max(1, clog2i(q.z));
  // Schedule from the exported ROMs.
  const auto srom = read_mem(dir + "/sched_nh" + std::to_string(nh) + ".mem");
  const auto grom = read_mem(dir + "/group_start_nh" + std::to_string(nh) + ".mem");
  std::vector<std::vector<Edge>> sched(q.mb);
  {
    int l = 0;
    for (const auto& w : srom) {
      sched[l].push_back({int(field(w, wsh, wcol)), int(field(w, 0, wsh))});
      if (field(w, wcol + wsh, 1)) ++l;
    }
    CHECK(l == q.mb);
  }
  CHECK(int(grom.size()) == q.mb);
  std::vector<int> lut;
  for (const auto& w : read_mem(dir + "/lut.mem")) lut.push_back(int(field(w, 0, vc.dec.ch_bits, true)));
  CHECK(lut == default_llr_lut(1, vc.dec.ch_bits));

  Encoder enc(q);
  int converged = 0;
  for (int v = 0; v < 3; ++v) {
    char name[16];
    std::snprintf(name, sizeof name, "/vec%03d", v);
    const std::string vd = dir + name;
    const long layers = expect_param(vd + "/expect.svh", "VEC_LAYERS");
    const bool conv = expect_param(vd + "/expect.svh", "VEC_CONVERGED") == 1;
    converged += conv;
    // Encoder vectors.
    const auto info_b = read_mem(vd + "/info.mem");
    std::vector<uint8_t> info(q.info_bits);
    for (int i = 0; i < q.info_bits; ++i) info[i] = uint8_t(field(info_b[i / 8], i % 8, 1));
    const auto cw = enc.encode(info);
    const auto par_b = read_mem(vd + "/parity.mem");
    bool par_ok = int(par_b.size()) * 8 == q.parity_bits();
    for (int j = 0; j < q.parity_bits() && par_ok; ++j)
      par_ok = field(par_b[j / 8], j % 8, 1) == cw[size_t(q.kb) * q.z + j];
    CHECK(par_ok);
    // Initial APP image (codeword order) from read.mem + lut.mem.
    const auto rd = read_mem(vd + "/read.mem");
    CHECK(int(rd.size()) == q.n_tx());
    std::vector<int> app(q.n_full());
    for (int p = 0; p < q.n_full(); ++p) {
      const int t = q.full_to_tx(p);
      app[p] = t < 0 ? app_max : lut[field(rd[t], 0, 1)];
    }
    // Replay every APP write; addresses must follow the exported schedule.
    const auto aw = read_mem(vd + "/app_wr.mem");
    size_t li = 0;
    bool addr_ok = true;
    for (long n = 0; n < layers && addr_ok; ++n) {
      const int l = int(n % q.mb);
      for (int k = 0; k < G && addr_ok; ++k) {
        const int g = (int(field(grom[l], 0, std::max(1, clog2i(G)))) + k) % G;
        for (const Edge& e : sched[l]) {
          if (li >= aw.size()) { addr_ok = false; break; }
          const auto& w = aw[li++];
          const long addr = field(w, nh * app_bits, waddr);
          if (addr != long(e.col) * G + (g + e.shift) % G) { addr_ok = false; break; }
          for (int b = 0; b < nh; ++b)
            app[size_t(addr / G) * q.z + size_t(b) * G + addr % G] = int(field(w, b * app_bits, app_bits, true));
        }
      }
    }
    CHECK(addr_ok);
    CHECK(li == aw.size() && long(aw.size()) == expect_param(vd + "/expect.svh", "VEC_APP_WRITES"));
    {  // parity-chain post-processing flips
      const int wbank = std::max(1, clog2i(nh));
      const auto pf = read_mem(vd + "/post.mem");
      CHECK(long(pf.size()) == expect_param(vd + "/expect.svh", "VEC_POST_FLIPS"));
      for (const auto& w : pf) {
        const long b = field(w, 0, wbank), addr = field(w, wbank, waddr);
        int& v = app[size_t(addr / G) * q.z + size_t(b) * G + addr % G];
        v = v == 0 ? -1 : -v;
      }
    }
    const auto hb = read_mem(vd + "/hard.mem");
    bool hard_ok = true;
    long be = 0;
    for (int i = 0; i < q.info_bits; ++i) {
      const long h = field(hb[i / 8], i % 8, 1);
      hard_ok &= h == long(app[i] < 0);
      be += h != info[i];
    }
    CHECK(hard_ok);  // replayed APP signs == dumped hard decisions
    CHECK(be == expect_param(vd + "/expect.svh", "VEC_INFO_BIT_ERRORS"));
    if (conv) CHECK(be == 0);
    // C2V records and layer flags.
    const auto c2 = read_mem(vd + "/c2v_wr.mem");
    CHECK(long(c2.size()) == layers * G);
    bool rec_ok = true;
    for (size_t i = 0; i < c2.size(); ++i) {
      const int dc = int(sched[(i / G) % q.mb].size());
      for (int t = 0; t < nh; ++t) {
        const long m1 = field(c2[i], t * rec, magb), m2 = field(c2[i], t * rec + magb, magb);
        const long ix = field(c2[i], t * rec + 2 * magb, widx);
        rec_ok &= m1 <= m2 && ix < dc;
      }
    }
    CHECK(rec_ok);
    const auto lf = read_mem(vd + "/layer.mem");
    CHECK(long(lf.size()) == layers);
    CHECK(long(read_mem(vd + "/et_check.mem").size()) == expect_param(vd + "/expect.svh", "VEC_ET_CHECKS"));
    if (conv) {  // exact early termination: the replayed hard decision is a codeword
      std::vector<uint8_t> hd(q.n_full());
      for (int p = 0; p < q.n_full(); ++p) hd[p] = app[p] < 0;
      CHECK(q.is_codeword(hd));
    }
  }
  CHECK(converged >= 2);
  int rescued = 0;
  for (int v = 0; v < 3; ++v) {
    char name[16];
    std::snprintf(name, sizeof name, "/vec%03d", v);
    rescued += expect_param(dir + name + "/expect.svh", "VEC_CHAIN_FIX") == 1;
  }
  if (plant_chain) CHECK(rescued >= 1);  // the post.mem path is exercised
  fs::remove_all(dir);
  std::printf("ok (%d/3 converged, %d rescued by chain fix)\n", converged, rescued);
}

// Early-termination rules: every stop is exact (converged => codeword), and
// flags+check stops no later than flags, flags no later than sweep, and the
// oracle no later than any of them. All rules follow the same trajectory.
static void test_early_termination(const QcCode& q, double p, int frames) {
  std::printf("early termination (BSC p=%g): ", p);
  std::mt19937_64 rng(31);
  Encoder enc(q);
  ChannelConfig cc;
  Channel ch(cc, p, q.rate());
  const EtMode modes[] = {EtMode::Sweep, EtMode::Flags, EtMode::FlagsCheck, EtMode::Syndrome};
  long tot[4] = {0, 0, 0, 0};
  int conv = 0;
  for (int f = 0; f < frames; ++f) {
    const auto cw = enc.encode(rand_bits(q.info_bits, rng));
    const auto tx = to_tx(q, cw);
    std::vector<uint8_t> rd(q.n_tx());
    ch.transmit(tx.data(), q.n_tx(), rng, rd.data(), nullptr);
    DecodeResult r[4];
    for (int m = 0; m < 4; ++m) {
      FixedConfig fc;
      fc.nh = 16;
      fc.max_iter = 12;
      fc.et_mode = modes[m];
      FixedDecoder dec(q, fc);
      std::vector<uint8_t> hard;
      r[m] = dec.decode_read(rd.data(), hard);
      if (r[m].converged) CHECK(q.is_codeword(hard));
      tot[m] += r[m].layers;
    }
    conv += r[0].converged;
    if (r[0].converged) {
      CHECK(r[1].converged && r[2].converged && r[3].converged);
      CHECK(r[2].layers <= r[1].layers && r[1].layers <= r[0].layers && r[3].layers <= r[2].layers);
    }
    CHECK(r[0].check_layers == 0 && r[1].check_layers == 0);
  }
  CHECK(conv > frames / 2);
  CHECK(tot[1] < tot[0]);  // flags actually saves layers
  std::printf("ok (%d/%d converged; avg layers sweep %.1f, flags %.1f, flags+check %.1f, oracle %.1f)\n", conv,
              frames, double(tot[0]) / frames, double(tot[1]) / frames, double(tot[2]) / frames,
              double(tot[3]) / frames);
}

// 7-series block-RAM tiling: every memory fits in what it is given, and the
// wide shallow APP memory uses the 72-bit simple-dual-port width.
static void test_bram7(const QcCode& q) {
  std::printf("7-series block RAM map: ");
  for (int nh : {32, 64, 128}) {
    FixedConfig c;
    c.nh = nh;
    double total = 0;
    for (const auto& it : bram7_map(q, c)) {
      CHECK(it.bram36 > 0);
      CHECK(it.bram36 * 36864.0 >= double(it.depth) * it.width);  // capacity (incl. parity bits)
      total += it.bram36;
    }
    CHECK(total < 135);  // fits an XC7A100T / XC7K70T
  }
  std::printf("ok\n");
}

// Construction: no info column repeats a shift (distinct_shifts), which
// removes the (1 + |a-b|, 2) info-bit + parity-chain trapping sets.
static void test_distinct_shifts(const QcCode& q) {
  std::printf("distinct shifts per info column: ");
  std::vector<std::vector<int>> sh(q.kb);
  for (const auto& L : q.layers)
    for (const Edge& e : L)
      if (e.col < q.kb) sh[e.col].push_back(e.shift);
  int rep = 0;
  for (auto& v : sh) {
    std::sort(v.begin(), v.end());
    rep += std::adjacent_find(v.begin(), v.end()) != v.end();
  }
  CHECK(rep == 0);
  std::printf("ok\n");
}

int main() {
  QcCode s = small_code();
  std::printf("%s", s.summary().c_str());
  test_encoder(s, 50);
  test_save_load(s);
  test_no_4cycles(s);
  test_noiseless(s);
  test_nh_invariance(s, 0.01, 30);
  test_corrects(s, 0.004, 30, true);
  test_corrects(s, 0.004, 30, false);
  test_llr_lut(s);
  test_early_termination(s, 0.01, 40);
  test_soft_read(s, SOFT_EBN0, 30);
  test_schedule_invariance(s, 16, 0.01, 10);
  test_schedule_invariance(s, 64, 0.01, 5);
  test_pipeline(s, 16, false);
  test_pipeline(s, 64, false);
  test_vectors(s, 16);
  test_vectors(s, 16, 6);
  test_chain_fix(s);
  test_chain_fix(small_code(64, 2000, 8 * 64, 7, 4));  // dv = 4, like the default code

  // Full-size default NAND code (16 KiB + 144 B metadata in an 18352 B page).
  BuildParams p;
  QcCode big = QcCode::build(p);
  std::printf("%s", big.summary().c_str());
  test_encoder(big, 5);
  test_no_4cycles(big);
  test_nh_invariance(big, 0.006, 2);
  test_corrects(big, 0.004, 3, true);
  test_pipeline(big, 64, true);
  test_bram7(big);
  test_distinct_shifts(big);

  std::printf(g_fail ? "\n%d CHECK(S) FAILED\n" : "\nall tests passed\n", g_fail);
  return g_fail ? 1 : 0;
}
