#include "qcldpc/code.hpp"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <random>
#include <sstream>
#include <stdexcept>

namespace qcldpc {
namespace {

inline int mod(long a, int z) {
  long r = a % z;
  return int(r < 0 ? r + z : r);
}

int clog2(long v) {
  int b = 0;
  while ((1L << b) < v) ++b;
  return b;
}

// Dense view of the base (shift) matrix used for construction and cycle analysis.
struct Base {
  int mb, nb, z;
  std::vector<int> S;  // -1 = zero block
  std::vector<std::vector<int>> row_cols, col_rows;

  Base(int mb_, int nb_, int z_)
      : mb(mb_), nb(nb_), z(z_), S(size_t(mb_) * nb_, -1), row_cols(mb_), col_rows(nb_) {}
  int at(int r, int c) const { return S[size_t(r) * nb + c]; }
  void add(int r, int c, int s) {
    if (at(r, c) >= 0) throw std::runtime_error("duplicate base entry");
    S[size_t(r) * nb + c] = s;
    row_cols[r].push_back(c);
    col_rows[c].push_back(r);
  }

  // For rows a != b that both have an entry in column j, enumerate every value
  // f such that a short cycle through column j closes exactly when
  //     S[a][j] - S[b][j] == f  (mod z).
  // fn(f, is4) is called once per 4-cycle path (a-j-b-c-a) and once per
  // 6-cycle path (a-j-b-c1-r-c2-a). Column j itself is never used in the path.
  template <class F>
  void paths(int a, int b, int j, F&& fn) const {
    for (int c1 : row_cols[b]) {
      if (c1 == j) continue;
      const int sb1 = at(b, c1);
      const int sa1 = at(a, c1);
      if (sa1 >= 0) fn(mod(long(sa1) - sb1, z), true);
      for (int r : col_rows[c1]) {
        if (r == a || r == b) continue;
        const int sr1 = at(r, c1);
        for (int c2 : row_cols[a]) {
          if (c2 == j || c2 == c1) continue;
          const int sr2 = at(r, c2);
          if (sr2 < 0) continue;
          fn(mod(long(at(a, c2)) - sr2 + sr1 - sb1, z), false);
        }
      }
    }
  }
};

Base to_base(const QcCode& q) {
  Base B(q.mb, q.nb, q.z);
  for (int r = 0; r < q.mb; ++r)
    for (const Edge& e : q.layers[r]) B.add(r, e.col, e.shift);
  return B;
}

}  // namespace

// ---------------------------------------------------------------------------
QcCode QcCode::build(const BuildParams& p, std::string* log) {
  if (p.z < 2) throw std::runtime_error("z must be >= 2");
  if (p.info_bits <= 0) throw std::runtime_error("info_bits must be > 0");
  QcCode q;
  q.z = p.z;
  q.info_bits = p.info_bits;
  q.kb = (p.info_bits + p.z - 1) / p.z;
  q.mb = p.parity_bits / p.z;
  if (q.mb < 3) throw std::runtime_error("need at least 3 block rows of parity (parity_bits >= 3*z)");
  if (p.dv < 2 || p.dv > q.mb) throw std::runtime_error("dv must be in [2, mb]");
  q.nb = q.kb + q.mb;
  const int z = q.z, mb = q.mb, kb = q.kb;

  Base B(mb, q.nb, z);
  std::vector<int> deg(mb, 0);
  std::vector<int> co(size_t(mb) * mb, 0);  // row-pair co-occurrence in base columns
  auto commit_col = [&](int c, const std::vector<int>& rows, const std::vector<int>& sh) {
    for (size_t k = 0; k < rows.size(); ++k) {
      B.add(rows[k], c, sh[k]);
      ++deg[rows[k]];
      for (size_t l = 0; l < k; ++l) {
        ++co[size_t(rows[k]) * mb + rows[l]];
        ++co[size_t(rows[l]) * mb + rows[k]];
      }
    }
  };

  // Parity part (fixed structure).
  const int x = mb / 2;
  const int a = 1;
  commit_col(kb, {0, x, mb - 1}, {a, 0, a});
  for (int j = 1; j < mb; ++j) commit_col(kb + j, {j - 1, j}, {0, 0});

  // Information part: greedy, row-degree balanced, shift chosen to avoid all
  // 4-cycles and (optionally) minimise 6-cycles.
  std::mt19937_64 rng(p.seed);
  constexpr long W4 = 1L << 24;
  std::vector<long> cost(z);
  long residual6 = 0, residual4 = 0, repeated = 0;
  for (int c = 0; c < kb; ++c) {
    std::vector<int> rows;
    for (int k = 0; k < p.dv; ++k) {
      long best = -1;
      int pick = -1, ties = 0;
      for (int r = 0; r < mb; ++r) {
        if (std::find(rows.begin(), rows.end(), r) != rows.end()) continue;
        long key = long(deg[r]) * 1000000;
        for (int rr : rows) key += co[size_t(r) * mb + rr];
        if (best < 0 || key < best) {
          best = key, pick = r, ties = 1;
        } else if (key == best && std::uniform_int_distribution<int>(0, ties++)(rng) == 0) {
          pick = r;
        }
      }
      rows.push_back(pick);
    }
    std::vector<int> sh(p.dv);
    sh[0] = std::uniform_int_distribution<int>(0, z - 1)(rng);
    for (int k = 1; k < p.dv; ++k) {
      std::fill(cost.begin(), cost.end(), 0);
      for (int i = 0; i < k; ++i) {
        const int sa = sh[i];
        B.paths(rows[i], rows[k], c, [&](int f, bool is4) {
          if (is4 || p.minimize6) cost[mod(long(sa) - f, z)] += is4 ? W4 : 1;
        });
        if (p.distinct_shifts) cost[sa] += W4;  // as costly as a 4-cycle
      }
      long best = -1;
      int pick = 0, ties = 0;
      for (int v = 0; v < z; ++v) {
        if (best < 0 || cost[v] < best) {
          best = cost[v], pick = v, ties = 1;
        } else if (cost[v] == best && std::uniform_int_distribution<int>(0, ties++)(rng) == 0) {
          pick = v;
        }
      }
      sh[k] = pick;
      for (int i = 0; i < k; ++i) repeated += sh[i] == pick;
      residual4 += best / W4;
      residual6 += best % W4;
    }
    commit_col(c, rows, sh);
  }

  q.layers.assign(mb, {});
  for (int r = 0; r < mb; ++r) {
    std::vector<int> cols = B.row_cols[r];
    std::sort(cols.begin(), cols.end());
    for (int c : cols) q.layers[r].push_back({c, B.at(r, c)});
  }
  q.validate();
  if (log) {
    std::ostringstream os;
    os << "construction: residual 4-cycle paths " << residual4 << ", 6-cycle paths " << residual6
       << " (greedy cost, info columns), repeated column shifts " << repeated << "\n";
    *log += os.str();
  }
  return q;
}

// ---------------------------------------------------------------------------
void QcCode::validate() {
  auto fail = [](const std::string& m) { throw std::runtime_error("invalid code: " + m); };
  if (z < 2 || mb < 3 || kb < 1 || nb != kb + mb) fail("dimensions");
  if (info_bits <= 0 || info_bits > kb * z || info_bits <= (kb - 1) * z) fail("info_bits vs kb*z");
  if (int(layers.size()) != mb) fail("layer count");
  Base B(mb, nb, z);
  for (int r = 0; r < mb; ++r)
    for (const Edge& e : layers[r]) {
      if (e.col < 0 || e.col >= nb || e.shift < 0 || e.shift >= z) fail("edge out of range");
      if (B.at(r, e.col) >= 0) fail("duplicate edge");
      B.add(r, e.col, e.shift);
    }
  for (int c = 0; c < kb; ++c)
    if (B.col_rows[c].size() < 2) fail("info column with weight < 2");
  // Weight-3 column kb.
  const auto& r0 = B.col_rows[kb];
  if (r0.size() != 3 || B.at(0, kb) < 0 || B.at(mb - 1, kb) < 0) fail("column kb must have weight 3 incl. rows 0, mb-1");
  x_row = -1;
  for (int r : r0)
    if (r != 0 && r != mb - 1) x_row = r;
  if (x_row < 1) fail("column kb middle entry");
  p0_s_end = B.at(0, kb);
  p0_s_mid = B.at(x_row, kb);
  if (B.at(mb - 1, kb) != p0_s_end) fail("column kb end shifts must be equal");
  if (p0_s_end == p0_s_mid) fail("column kb shifts degenerate");
  for (int j = 1; j < mb; ++j) {
    const int c = kb + j;
    if (B.col_rows[c].size() != 2 || B.at(j - 1, c) != 0 || B.at(j, c) != 0) fail("dual-diagonal column");
  }
}

long QcCode::base_edges() const {
  long n = 0;
  for (const auto& l : layers) n += long(l.size());
  return n;
}
int QcCode::max_row_degree() const {
  size_t m = 0;
  for (const auto& l : layers) m = std::max(m, l.size());
  return int(m);
}
int QcCode::min_row_degree() const {
  size_t m = layers.empty() ? 0 : layers[0].size();
  for (const auto& l : layers) m = std::min(m, l.size());
  return int(m);
}

long QcCode::syndrome_weight(const std::vector<uint8_t>& cw) const {
  if (int(cw.size()) != n_full()) throw std::runtime_error("syndrome: wrong length");
  long w = 0;
  for (int r = 0; r < mb; ++r)
    for (int i = 0; i < z; ++i) {
      uint8_t s = 0;
      for (const Edge& e : layers[r]) s ^= cw[size_t(e.col) * z + (i + e.shift) % z];
      w += s & 1;
    }
  return w;
}
bool QcCode::is_codeword(const std::vector<uint8_t>& cw) const { return syndrome_weight(cw) == 0; }

CycleStats QcCode::count_cycles() const {
  Base B = to_base(*this);
  CycleStats st;
  for (int j = 0; j < nb; ++j) {
    const auto& rows = B.col_rows[j];
    for (size_t i1 = 0; i1 < rows.size(); ++i1)
      for (size_t i2 = i1 + 1; i2 < rows.size(); ++i2) {
        const int a = rows[i1], b = rows[i2];
        const int d = mod(long(B.at(a, j)) - B.at(b, j), z);
        B.paths(a, b, j, [&](int f, bool is4) {
          if (f == d) (is4 ? st.cycles4 : st.cycles6)++;
        });
      }
  }
  st.cycles4 /= 2;  // each 4-cycle is found from both of its columns
  st.cycles6 /= 3;  // each 6-cycle is found from each of its three columns
  return st;
}

std::string QcCode::summary() const {
  std::ostringstream os;
  os << "QC-LDPC code\n"
     << "  z (circulant)      : " << z << "\n"
     << "  base matrix        : " << mb << " x " << nb << "  (kb=" << kb << " info, mb=" << mb << " parity)\n"
     << "  info bits          : " << info_bits << " (" << info_bits / 8.0 << " B), shortened " << shortened_bits() << "\n"
     << "  parity bits        : " << parity_bits() << " (" << parity_bits() / 8.0 << " B)\n"
     << "  transmitted bits   : " << n_tx() << " (" << n_tx() / 8.0 << " B)\n"
     << "  code rate          : " << rate() << "\n"
     << "  circulants / edges : " << base_edges() << " / " << edges() << "\n"
     << "  row degree         : " << min_row_degree() << ".." << max_row_degree() << "\n";
  return os.str();
}

// ---------------------------------------------------------------------------
void QcCode::save(const std::string& path) const {
  std::ofstream f(path);
  if (!f) throw std::runtime_error("cannot write " + path);
  f << "QCLDPC 1\n";
  f << "z " << z << " mb " << mb << " kb " << kb << " info_bits " << info_bits << "\n";
  f << "# one line per layer: L <degree> <col>:<shift> ...  (edge order = processing order)\n";
  for (const auto& l : layers) {
    f << "L " << l.size();
    for (const Edge& e : l) f << ' ' << e.col << ':' << e.shift;
    f << '\n';
  }
}

QcCode QcCode::load(const std::string& path) {
  std::ifstream f(path);
  if (!f) throw std::runtime_error("cannot read " + path);
  std::string tok;
  int ver = 0;
  f >> tok >> ver;
  if (tok != "QCLDPC" || ver != 1) throw std::runtime_error("bad header in " + path);
  QcCode q;
  std::string k;
  for (int i = 0; i < 4; ++i) {
    int v;
    f >> k >> v;
    if (k == "z") q.z = v;
    else if (k == "mb") q.mb = v;
    else if (k == "kb") q.kb = v;
    else if (k == "info_bits") q.info_bits = v;
    else throw std::runtime_error("unknown key " + k);
  }
  q.nb = q.kb + q.mb;
  std::string line;
  while (std::getline(f, line)) {
    if (line.empty() || line[0] == '#') continue;
    std::istringstream ls(line);
    std::string tag;
    size_t n;
    ls >> tag >> n;
    if (tag != "L") throw std::runtime_error("bad line: " + line);
    std::vector<Edge> l;
    for (size_t i = 0; i < n; ++i) {
      std::string e;
      ls >> e;
      auto pos = e.find(':');
      if (pos == std::string::npos) throw std::runtime_error("bad edge: " + e);
      l.push_back({std::stoi(e.substr(0, pos)), std::stoi(e.substr(pos + 1))});
    }
    q.layers.push_back(std::move(l));
  }
  q.validate();
  return q;
}

// ---------------------------------------------------------------------------
void QcCode::export_rtl(const std::string& dir) const {
  namespace fs = std::filesystem;
  fs::create_directories(dir);
  const int wcol = std::max(1, clog2(nb));
  const int wsh = std::max(1, clog2(z));
  const int wdeg = clog2(max_row_degree() + 1);
  const int wword = 1 + wcol + wsh;
  // Encoder column ROM: per info column, its (layer, shift) pairs.
  const int wlay = std::max(1, clog2(mb));
  std::vector<std::vector<Edge>> info_cols(kb);  // Edge.col holds the layer here
  for (int l = 0; l < mb; ++l)
    for (const Edge& e : layers[l])
      if (e.col < kb) info_cols[e.col].push_back({l, e.shift});
  int enc_dv = 0;
  for (const auto& v : info_cols) enc_dv = std::max(enc_dv, int(v.size()));
  const int went = 1 + wlay + wsh;

  {
    std::ofstream f(fs::path(dir) / "qc_code_pkg.sv");
    f << "// Auto-generated by qcldpc. Do not edit.\n"
      << "package qc_code_pkg;\n"
      << "  localparam int Z          = " << z << ";\n"
      << "  localparam int MB         = " << mb << ";\n"
      << "  localparam int KB         = " << kb << ";\n"
      << "  localparam int NB         = " << nb << ";\n"
      << "  localparam int INFO_BITS  = " << info_bits << ";\n"
      << "  localparam int SHORTENED  = " << shortened_bits() << ";\n"
      << "  localparam int N_TX       = " << n_tx() << ";\n"
      << "  localparam int NUM_CIRC   = " << base_edges() << ";\n"
      << "  localparam int MAX_DEG    = " << max_row_degree() << ";\n"
      << "  localparam int X_ROW      = " << x_row << ";\n"
      << "  localparam int P0_S_END   = " << p0_s_end << ";\n"
      << "  localparam int P0_S_MID   = " << p0_s_mid << ";\n"
      << "  localparam int W_COL      = " << wcol << ";\n"
      << "  localparam int W_SHIFT    = " << wsh << ";\n"
      << "  localparam int W_DEG      = " << wdeg << ";\n"
      << "  // schedule.mem word: {last_in_layer[1], col[W_COL], shift[W_SHIFT]}\n"
      << "  localparam int W_SCHED    = " << wword << ";\n"
      << "  // enc_columns.mem: one line per info column, ENC_DV entries, entry 0 in\n"
      << "  // the low bits; entry = {valid[1], layer[W_LAYER], shift[W_SHIFT]}\n"
      << "  localparam int W_LAYER    = " << wlay << ";\n"
      << "  localparam int ENC_DV     = " << enc_dv << ";\n"
      << "  localparam int W_ENC_ENTRY = " << went << ";\n"
      << "  localparam int W_ENC_WORD = " << went * enc_dv << ";\n"
      << "  // layer_offset.mem: MB + 1 entries, first schedule entry of each layer\n"
      << "  // (the same in every schedule), last = NUM_CIRC\n"
      << "  localparam int W_EOFF     = " << clog2(base_edges() + 1) << ";\n"
      << "  // col_layer_mask.mem: NB lines of MB bits, bit l set if column c is in layer l\n"
      << "endpackage\n";
  }
  {
    std::ofstream f(fs::path(dir) / "schedule.mem");
    const int hexd = (wword + 3) / 4;
    for (const auto& l : layers)
      for (size_t i = 0; i < l.size(); ++i) {
        uint64_t w = (uint64_t(i + 1 == l.size()) << (wcol + wsh)) | (uint64_t(l[i].col) << wsh) | uint64_t(l[i].shift);
        char buf[32];
        std::snprintf(buf, sizeof buf, "%0*llx\n", hexd, (unsigned long long)w);
        f << buf;
      }
  }
  {
    std::ofstream f(fs::path(dir) / "enc_columns.mem");
    const int bits = went * enc_dv, hexd = (bits + 3) / 4;
    for (const auto& v : info_cols) {
      std::vector<uint8_t> w(size_t(hexd) * 4, 0);  // LSB-first bits
      for (size_t k = 0; k < v.size(); ++k) {
        const uint64_t ent = (uint64_t(1) << (wlay + wsh)) | (uint64_t(v[k].col) << wsh) | uint64_t(v[k].shift);
        for (int b = 0; b < went; ++b) w[k * went + b] = uint8_t((ent >> b) & 1);
      }
      std::string line(hexd, '0');
      for (int d = 0; d < hexd; ++d) {
        int x = 0;
        for (int b = 0; b < 4; ++b) x |= w[size_t(d) * 4 + b] << b;
        line[hexd - 1 - d] = "0123456789abcdef"[x];
      }
      f << line << '\n';
    }
  }
  {
    std::ofstream f(fs::path(dir) / "layer_offset.mem");
    const int hexd = (clog2(base_edges() + 1) + 3) / 4;
    long off = 0;
    for (int l = 0; l <= mb; ++l) {
      char buf[32];
      std::snprintf(buf, sizeof buf, "%0*lx\n", hexd, off);
      f << buf;
      if (l < mb) off += long(layers[l].size());
    }
  }
  {
    std::ofstream f(fs::path(dir) / "col_layer_mask.mem");
    const int hexd = (mb + 3) / 4;
    std::vector<std::vector<uint8_t>> m(nb, std::vector<uint8_t>(size_t(hexd) * 4, 0));
    for (int l = 0; l < mb; ++l)
      for (const Edge& e : layers[l]) m[e.col][l] = 1;
    for (const auto& bits : m) {
      std::string line(hexd, '0');
      for (int d = 0; d < hexd; ++d) {
        int x = 0;
        for (int b = 0; b < 4; ++b) x |= bits[size_t(d) * 4 + b] << b;
        line[hexd - 1 - d] = "0123456789abcdef"[x];
      }
      f << line << '\n';
    }
  }
  {
    std::ofstream f(fs::path(dir) / "layer_degree.mem");
    for (const auto& l : layers) {
      char buf[32];
      std::snprintf(buf, sizeof buf, "%0*x\n", (wdeg + 3) / 4, unsigned(l.size()));
      f << buf;
    }
  }
}

}  // namespace qcldpc
