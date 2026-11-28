// Self-checks for the C++ model. Plain asserts, no framework.
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <random>

#include "qcldpc/channel.hpp"
#include "qcldpc/code.hpp"
#include "qcldpc/decoder.hpp"
#include "qcldpc/encoder.hpp"

using namespace qcldpc;

static int g_fail = 0;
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
    std::vector<int8_t> llr(q.n_tx());
    ch.transmit(tx.data(), q.n_tx(), rng, llr.data(), nullptr);
    std::vector<uint8_t> ref_hard;
    DecodeResult ref;
    for (size_t k = 0; k < nhs.size(); ++k) {
      FixedConfig cfg;
      cfg.nh = nhs[k];
      cfg.max_iter = 10;
      FixedDecoder dec(q, cfg);
      std::vector<uint8_t> hard;
      auto r = dec.decode(llr.data(), hard);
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
    std::vector<int8_t> lq(q.n_tx());
    std::vector<double> ld(q.n_tx());
    ch.transmit(tx.data(), q.n_tx(), rng, lq.data(), ld.data());
    for (int i = 0; i < q.n_tx(); ++i) raw += (lq[i] < 0) != tx[i];
    std::vector<uint8_t> hard;
    auto r = fixed ? fd.decode(lq.data(), hard) : fl.decode(ld.data(), hard);
    ok += r.converged && hard == cw;
  }
  CHECK(raw > 0);
  CHECK(ok == frames);
  std::printf("ok (%d/%d, %ld raw errors)\n", ok, frames, raw);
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

  // Full-size default NAND code (16 KiB + 128 B in 18560 B).
  BuildParams p;
  QcCode big = QcCode::build(p);
  std::printf("%s", big.summary().c_str());
  test_encoder(big, 5);
  test_no_4cycles(big);
  test_nh_invariance(big, 0.006, 2);
  test_corrects(big, 0.004, 3, true);

  std::printf(g_fail ? "\n%d CHECK(S) FAILED\n" : "\nall tests passed\n", g_fail);
  return g_fail ? 1 : 0;
}
