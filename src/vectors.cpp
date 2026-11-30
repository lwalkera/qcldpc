#include "qcldpc/vectors.hpp"

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <memory>
#include <random>
#include <sstream>
#include <stdexcept>

#include "qcldpc/encoder.hpp"

namespace qcldpc {

namespace {

int clog2(long v) {
  int b = 0;
  while ((1L << b) < v) ++b;
  return b;
}

// Packs fields LSB-first into a wide word and prints it as hex, MSB first.
class Word {
 public:
  explicit Word(int width) : width_(width), bits_(width, 0) {}
  void clear() { std::fill(bits_.begin(), bits_.end(), 0), pos_ = 0; }
  void push(long v, int w) {
    for (int i = 0; i < w; ++i) bits_[pos_ + i] = uint8_t((v >> i) & 1);
    pos_ += w;
  }
  void write(std::ostream& os) const {
    static const char* hex = "0123456789abcdef";
    const int nd = (width_ + 3) / 4;
    std::string s(nd, '0');
    for (int d = 0; d < nd; ++d) {
      int v = 0;
      for (int b = 0; b < 4; ++b) {
        const int i = d * 4 + b;
        if (i < width_) v |= bits_[i] << b;
      }
      s[nd - 1 - d] = hex[v];
    }
    os << s << '\n';
  }

 private:
  int width_, pos_ = 0;
  std::vector<uint8_t> bits_;
};

void write_bytes(const std::string& path, const uint8_t* bits, long nbits) {
  std::ofstream f(path);
  char buf[8];
  for (long b = 0; b < nbits; b += 8) {
    unsigned v = 0;
    for (int i = 0; i < 8 && b + i < nbits; ++i) v |= unsigned(bits[b + i] & 1) << i;
    std::snprintf(buf, sizeof buf, "%02x\n", v);
    f << buf;
  }
}

struct Widths {
  int addr, bank, app, magb, idx, rec, app_word, c2v_word;
};

class Recorder : public DecodeObserver {
 public:
  Recorder(const std::string& dir, int mb, const FixedConfig& c, const Widths& w, int trace_layers)
      : nh_(c.nh), mb_(mb), w_(w), limit_(trace_layers), app_(dir + "/app_wr.mem"), c2v_(dir + "/c2v_wr.mem"),
        lay_(dir + "/layer.mem"), et_(dir + "/et_check.mem"), post_(dir + "/post.mem"), aw_(w.app_word),
        cw_(w.c2v_word), ew_(16 + 2 * mb), pw_(w.bank + w.addr) {}
  void app_write(int, int, int, int addr, const int16_t* bank) override {
    if (!on()) return;
    aw_.clear();
    for (int b = 0; b < nh_; ++b) aw_.push(bank[b], w_.app);
    aw_.push(addr, w_.addr);
    aw_.write(app_);
    ++app_lines;
  }
  void c2v_write(int, int, int, const uint8_t* m1, const uint8_t* m2, const uint16_t* idx,
                 const uint8_t* sp) override {
    if (!on()) return;
    cw_.clear();
    for (int t = 0; t < nh_; ++t) {
      cw_.push(m1[t], w_.magb);
      cw_.push(m2[t], w_.magb);
      cw_.push(idx[t], w_.idx);
      cw_.push(sp[t], 1);
    }
    cw_.write(c2v_);
    ++c2v_lines;
  }
  void layer_done(int, bool clean) override {
    if (!on()) return;
    lay_ << (clean ? "1\n" : "0\n");
    ++layers;
  }
  void et_check(int after_layers, const std::vector<int>& checked, const std::vector<char>& passed) override {
    // Not limited by trace_iters: check passes decide when decoding stops.
    std::vector<char> cm(mb_, 0), pm(mb_, 0);
    for (size_t i = 0; i < checked.size(); ++i) cm[checked[i]] = 1, pm[checked[i]] = passed[i];
    ew_.clear();
    ew_.push(after_layers, 16);
    for (int l = 0; l < mb_; ++l) ew_.push(cm[l], 1);
    for (int l = 0; l < mb_; ++l) ew_.push(pm[l], 1);
    ew_.write(et_);
    ++et_lines;
  }
  void post_flip(int addr, int bank) override {
    pw_.clear();
    pw_.push(bank, w_.bank);
    pw_.push(addr, w_.addr);
    pw_.write(post_);
    ++post_lines;
  }
  long app_lines = 0, c2v_lines = 0, layers = 0, et_lines = 0, post_lines = 0;

 private:
  bool on() const { return limit_ <= 0 || layers < limit_; }
  int nh_, mb_;
  Widths w_;
  long limit_;
  std::ofstream app_, c2v_, lay_, et_, post_;
  Word aw_, cw_, ew_, pw_;
};

const char* kFormat = R"(qcldpc test vectors
===================

All .mem files are $readmemh text: one hex word per line, MSB first. Wide
words are packed LSB-first in the field order given, so the first field listed
is in the lowest bits. Signed values are two's complement in their field width.
Widths are in vectors_pkg.sv.

lut.mem         2^READ_BITS entries, W_CH bits each: LLR for read pattern p
                (pattern 0 = strongest '0', MSB = hard-read bit).

vecNNN/read.mem     N_TX lines, READ_BITS bits: read pattern of transmitted
                    bit i (transmitted order: info bits, then parity bits;
                    the shortened info tail is not transmitted).
vecNNN/info.mem     INFO_BITS/8 lines: info bytes sent. Info bit p is bit
                    (p % 8) of byte p / 8.
vecNNN/parity.mem   parity bytes from the encoder, same bit order (parity
                    bit j is codeword bit KB*Z + j). Encoder vectors: info.mem
                    in, parity.mem out.
vecNNN/app_wr.mem   one line per APP write, in issue order (iteration, layer,
                    group slot, schedule position): W_APP_WORD bits =
                    { bank[0] (W_APP), bank[1], ..., bank[NH-1], addr (W_ADDR) }
                    listed LSB-first, i.e. bits [b*W_APP +: W_APP] hold bank b
                    and the top W_ADDR bits hold the bank address
                    addr = col * G + (u mod G). The decoder's initial APP load
                    is not included (it is LUT[read] for transmitted bits and
                    +APP_MAX for shortened bits).
vecNNN/c2v_wr.mem   one line per group (iteration, layer, group slot): the new
                    compressed C2V record of each lane, lane 0 in the lowest
                    bits, W_C2V_REC bits per lane =
                    { min1 (W_MAG), min2 (W_MAG), idx (W_IDX), sign_prod (1) }
                    listed LSB-first. Lane t of group g in layer l is row
                    l*Z + g + t*G. idx is the schedule position of min1.
vecNNN/layer.mem    one line per processed layer: the layer's early-termination
                    flag. ET_MODE flags / flags+check: 1 if the parity of the
                    APP signs the layer wrote is even for every row (the layer
                    becomes verified). ET_MODE sweep: 1 if the layer was clean.
vecNNN/et_check.mem one line per read-only check pass (flags+check), W_ET_WORD
                    bits = { after_layers (16), checked[0..MB-1],
                    passed[0..MB-1] } LSB-first: the pass runs after
                    after_layers processed layers; bit l of checked / passed
                    marks layer l checked / satisfied. Always complete (not
                    limited by --trace-iters).
vecNNN/post.mem     parity-chain post-processing (CHAIN_FIX): one line per APP
                    sign flipped after a failed decode was rescued, W_POST_WORD
                    bits = { bank (W_BANK), addr (W_ADDR) } LSB-first. Apply
                    after all app_wr.mem writes: value v -> -v, and 0 -> -1
                    (the hard decision flips). Empty unless
                    VEC_CHAIN_FIX.
vecNNN/hard.mem     decoded info bytes (APP sign at the end), same bit order
                    as info.mem.
vecNNN/expect.svh   VEC_* localparams: CONVERGED, LAYERS processed,
                    TRACE_LAYERS dumped, APP_WRITES / C2V_WRITES /
                    ET_CHECKS / POST_FLIPS lines, CHAIN_FIX (rescued),
                    RAW_ERRORS in the hard-read bits, INFO_BIT_ERRORS after
                    decoding.

Order of traffic within a layer follows the schedule: group slot k processes
group g = (group_start[l] + k) mod G, and edges in sched_nh<NH>.mem order.
)";

}  // namespace

std::string write_test_vectors(const QcCode& q, const VectorConfig& vc, const std::string& dir) {
  namespace fs = std::filesystem;
  FixedConfig dc = vc.dec;
  if (dc.llr_lut.empty()) dc.llr_lut = default_llr_lut(dc.read_bits, dc.ch_bits);
  check_llr_lut(dc.read_bits, dc.ch_bits, dc.llr_lut);
  ChannelConfig cc = vc.chan;
  cc.read_bits = dc.read_bits;
  cc.ch_bits = dc.ch_bits;
  if (vc.points.empty() || vc.frames_per_point < 1) throw std::runtime_error("no vectors requested");

  const int G = q.z / dc.nh;
  Widths w;
  w.addr = clog2(long(q.nb) * G);
  w.bank = std::max(1, clog2(dc.nh));
  w.app = dc.app_bits;
  w.magb = dc.c2v_bits - 1;
  w.idx = clog2(q.max_row_degree());
  w.rec = 2 * w.magb + w.idx + 1;
  w.app_word = dc.nh * w.app + w.addr;
  w.c2v_word = dc.nh * w.rec;
  const int nvec = int(vc.points.size()) * vc.frames_per_point;
  const int nlev = 1 << dc.read_bits;

  fs::create_directories(dir);
  std::ofstream(fs::path(dir) / "FORMAT.txt") << kFormat;
  {
    std::ofstream f(fs::path(dir) / "lut.mem");
    Word lw(dc.ch_bits);
    for (int v : dc.llr_lut) {
      lw.clear();
      lw.push(v, dc.ch_bits);
      lw.write(f);
    }
  }
  {
    std::ofstream f(fs::path(dir) / "vectors_pkg.sv");
    f << "// Auto-generated by qcldpc. Do not edit. See FORMAT.txt.\n"
      << "package vectors_pkg;\n"
      << "  localparam int NUM_VECTORS = " << nvec << ";\n"
      << "  localparam int NH          = " << dc.nh << ";\n"
      << "  localparam int G           = " << G << ";\n"
      << "  localparam int Z           = " << q.z << ";\n"
      << "  localparam int MB          = " << q.mb << ";\n"
      << "  localparam int KB          = " << q.kb << ";\n"
      << "  localparam int N_TX        = " << q.n_tx() << ";\n"
      << "  localparam int INFO_BITS   = " << q.info_bits << ";\n"
      << "  localparam int PARITY_BITS = " << q.parity_bits() << ";\n"
      << "  localparam int READ_BITS   = " << dc.read_bits << ";\n"
      << "  localparam int W_CH        = " << dc.ch_bits << ";\n"
      << "  localparam int W_APP       = " << w.app << ";\n"
      << "  localparam int APP_MAX     = " << (1 << (w.app - 1)) - 1 << ";\n"
      << "  localparam int W_ADDR      = " << w.addr << ";\n"
      << "  localparam int W_BANK      = " << w.bank << ";\n"
      << "  localparam bit CHAIN_FIX   = 1'b" << (dc.chain_fix ? 1 : 0) << ";\n"
      << "  localparam int W_POST_WORD = " << w.bank + w.addr << ";\n"
      << "  localparam int W_MAG       = " << w.magb << ";\n"
      << "  localparam int W_IDX       = " << w.idx << ";\n"
      << "  localparam int W_C2V_REC   = " << w.rec << ";\n"
      << "  localparam int W_APP_WORD  = " << w.app_word << ";\n"
      << "  localparam int W_C2V_WORD  = " << w.c2v_word << ";\n"
      << "  localparam int MAX_ITER    = " << dc.iter_limit() << ";  // for this set's read mode\n"
      << "  localparam bit EARLY_TERM  = 1'b" << (dc.early_term ? 1 : 0) << ";\n"
      << "  // 0 sweep, 1 flags, 2 flags+check (decoder.hpp EtMode)\n"
      << "  localparam int ET_MODE     = " << int(dc.et_mode) << ";\n"
      << "  localparam int ET_CHECK_MAX = " << dc.et_check_max << ";\n"
      << "  localparam int W_ET_WORD   = " << 16 + 2 * q.mb << ";\n"
      << "endpackage\n";
  }

  // Self-contained set: code tables and the schedule the traffic follows.
  q.export_rtl(dir);
  {
    PipeParams pp = vc.pipe;
    pp.nh = dc.nh;
    const Schedule s = dc.schedule.empty() ? Schedule::natural(q, dc.nh) : dc.schedule;
    export_schedule(q, s, pp, simulate_pipeline(q, s, pp), dir);
  }

  Encoder enc(q);
  FixedDecoder dec(q, dc);
  std::ostringstream summary;
  int vi = 0;
  for (double pt : vc.points) {
    std::unique_ptr<Channel> ch;
    if (pt != 0) ch = std::make_unique<Channel>(cc, pt, q.rate());
    for (int f = 0; f < vc.frames_per_point; ++f, ++vi) {
      char name[16];
      std::snprintf(name, sizeof name, "vec%03d", vi);
      const std::string vd = (fs::path(dir) / name).string();
      fs::create_directories(vd);
      std::mt19937_64 rng(vc.seed * 0x9E3779B97F4A7C15ull + uint64_t(vi) * 0xD1B54A32D192ED03ull);
      std::vector<uint8_t> info(q.info_bits);
      for (auto& b : info) b = rng() & 1;
      const auto cw = enc.encode(info);
      const auto tx = to_tx(q, cw);
      std::vector<uint8_t> rd(q.n_tx());
      if (ch) ch->transmit(tx.data(), q.n_tx(), rng, rd.data(), nullptr);
      else
        for (int i = 0; i < q.n_tx(); ++i) rd[i] = uint8_t(tx[i] ? nlev - 1 : 0);
      if (vc.plant_chain > 0) {  // parity chain kb+j .. kb+j+k-1 at one offset, read as strongly wrong
        const int k = std::min(vc.plant_chain, q.mb - 1);
        const int start = 1 + int(rng() % uint64_t(q.mb - 1 - k + 1));
        const int off = int(rng() % uint64_t(q.z));
        for (int i = 0; i < k; ++i) {
          const int t = q.full_to_tx((q.kb + start + i) * q.z + off);
          rd[t] = uint8_t(tx[t] ? 0 : nlev - 1);
        }
      }

      if (vc.plant_kb_chain > 0) {   // kb bit j + runs ending on its rows in layers x_row and mb-1
        const int k = std::min(vc.plant_kb_chain, (q.mb - 2 - q.x_row) / 2);
        const int j = int(rng() % uint64_t(q.z));
        const int tx_ = (j - q.p0_s_mid + q.z) % q.z;  // row offset of kb's bit j in layer x_row
        const int tl = (j - q.p0_s_end + q.z) % q.z;   // ... and in layer mb-1
        std::vector<int> bits{q.kb * q.z + j};
        // staircase column kb+r covers rows r-1 and r
        for (int i = 1; i <= k; ++i) bits.push_back((q.kb + q.x_row + i) * q.z + tx_);   // rows x_row .. x_row+k
        for (int i = 0; i < k; ++i) bits.push_back((q.kb + q.mb - 1 - i) * q.z + tl);    // rows mb-1-k .. mb-1
        for (int p : bits) {
          const int tt = q.full_to_tx(p);
          rd[tt] = uint8_t(tx[tt] ? 0 : nlev - 1);
        }
      }

      long raw = 0;
      {
        std::ofstream rf(vd + "/read.mem");
        char buf[8];
        for (int i = 0; i < q.n_tx(); ++i) {
          raw += (rd[i] >> (dc.read_bits - 1)) != tx[i];
          std::snprintf(buf, sizeof buf, "%x\n", unsigned(rd[i]));
          rf << buf;
        }
      }
      write_bytes(vd + "/info.mem", info.data(), q.info_bits);
      write_bytes(vd + "/parity.mem", cw.data() + size_t(q.kb) * q.z, q.parity_bits());

      DecodeResult r;
      std::vector<uint8_t> hard;
      long app_lines, c2v_lines, tlayers, et_lines, post_lines;
      {
        Recorder rec(vd, q.mb, dc, w, vc.trace_iters > 0 ? vc.trace_iters * q.mb : 0);
        dec.set_observer(&rec);
        r = dec.decode_read(rd.data(), hard);
        dec.set_observer(nullptr);
        app_lines = rec.app_lines, c2v_lines = rec.c2v_lines, tlayers = rec.layers, et_lines = rec.et_lines;
        post_lines = rec.post_lines;
      }
      write_bytes(vd + "/hard.mem", hard.data(), q.info_bits);
      long be = 0;
      for (int i = 0; i < q.info_bits; ++i) be += hard[i] != info[i];
      {
        std::ofstream e(vd + "/expect.svh");
        std::ostringstream what;
        if (!ch) what << "noiseless";
        else if (cc.kind == ChannelConfig::BSC) what << "BSC p=" << pt;
        else what << "AWGN Eb/N0=" << pt << " dB";
        what << ", " << dc.read_bits << "-bit read, LUT in ../lut.mem";
        e << "// Auto-generated by qcldpc. " << name << ": " << what.str() << "\n"
          << "localparam bit VEC_CONVERGED       = 1'b" << (r.converged ? 1 : 0) << ";\n"
          << "localparam int VEC_LAYERS          = " << r.layers << ";\n"
          << "localparam int VEC_TRACE_LAYERS    = " << tlayers << ";\n"
          << "localparam int VEC_APP_WRITES      = " << app_lines << ";\n"
          << "localparam int VEC_C2V_WRITES      = " << c2v_lines << ";\n"
          << "localparam int VEC_ET_CHECKS       = " << et_lines << ";\n"
          << "localparam bit VEC_CHAIN_FIX       = 1'b" << r.chain_fix << ";\n"
          << "localparam int VEC_POST_FLIPS      = " << post_lines << ";\n"
          << "localparam int VEC_RAW_ERRORS      = " << raw << ";\n"
          << "localparam int VEC_INFO_BIT_ERRORS = " << be << ";\n";
      }
      char line[200];
      std::snprintf(line, sizeof line, "%s  point %-8g raw errors %6ld  %s after %3d layers (%.2f it), %ld info bit errors\n",
                    name, pt, raw, r.converged ? "converged" : "NOT converged", r.layers, double(r.layers) / q.mb, be);
      summary << line;
    }
  }
  return summary.str();
}

}  // namespace qcldpc
