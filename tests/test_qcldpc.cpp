// Self-checks for the C++ model. Plain asserts, no framework.
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <random>

#include "qcldpc/channel.hpp"
#include "qcldpc/code.hpp"
#include "qcldpc/decoder.hpp"
#include "qcldpc/encoder.hpp"
#include "qcldpc/schedule.hpp"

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

static QcCode small_code(int z = 64, int info = 2000, int parity = 8 * 64, uint64_t seed = 7) {
  BuildParams p;
  p.info_bits = info;  // not a multiple of z -> exercises shortening
  p.parity_bits = parity;
  p.z = z;
  p.dv = 3;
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
  FixedConfig cfg;
  cfg.nh = 8;
  FixedDecoder dec(q, cfg);
  auto cw = enc.encode(rand_bits(q.info_bits, rng));
  auto tx = to_tx(q, cw);
  std::vector<int8_t> llr(q.n_tx());
  for (int i = 0; i < q.n_tx(); ++i) llr[i] = tx[i] ? -7 : 7;
  std::vector<uint8_t> hard;
  auto r = dec.decode(llr.data(), hard);
  CHECK(r.converged);
  CHECK(r.layers == q.mb);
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
  FixedConfig bad;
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
  test_soft_read(s, SOFT_EBN0, 30);
  test_schedule_invariance(s, 16, 0.01, 10);
  test_schedule_invariance(s, 64, 0.01, 5);
  test_pipeline(s, 16, false);
  test_pipeline(s, 64, false);

  // Full-size default NAND code (16 KiB + 144 B metadata in an 18352 B page).
  BuildParams p;
  QcCode big = QcCode::build(p);
  std::printf("%s", big.summary().c_str());
  test_encoder(big, 5);
  test_no_4cycles(big);
  test_nh_invariance(big, 0.006, 2);
  test_corrects(big, 0.004, 3, true);
  test_pipeline(big, 64, true);

  std::printf(g_fail ? "\n%d CHECK(S) FAILED\n" : "\nall tests passed\n", g_fail);
  return g_fail ? 1 : 0;
}
