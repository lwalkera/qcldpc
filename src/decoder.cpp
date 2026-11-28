#include "qcldpc/decoder.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <stdexcept>

namespace qcldpc {

namespace {
int clog2(long v) {
  int b = 0;
  while ((1L << b) < v) ++b;
  return b;
}
std::vector<long> edge_offsets(const QcCode& q) {
  std::vector<long> off(q.mb + 1, 0);
  for (int l = 0; l < q.mb; ++l) off[l + 1] = off[l] + long(q.layers[l].size());
  return off;
}
}  // namespace

std::vector<int> default_llr_lut(int read_bits, int ch_bits) {
  if (read_bits < 1 || read_bits > 4) throw std::runtime_error("read_bits must be 1..4");
  const int n = 1 << read_bits, m = (1 << (ch_bits - 1)) - 1;
  std::vector<int> lut(n);
  for (int p = 0; p < n; ++p) lut[p] = int(std::lround(double(m) * (n - 1 - 2 * p) / (n - 1)));
  return lut;
}

std::vector<int> parse_llr_lut(const std::string& s) {
  std::vector<int> v;
  std::stringstream ss(s);
  std::string tok;
  while (std::getline(ss, tok, ',')) v.push_back(std::stoi(tok));
  return v;
}

void check_llr_lut(int read_bits, int ch_bits, const std::vector<int>& lut) {
  if (read_bits < 1 || read_bits > 4) throw std::runtime_error("read_bits must be 1..4");
  const int m = (1 << (ch_bits - 1)) - 1;
  if (lut.size() != size_t(1) << read_bits)
    throw std::runtime_error("LLR LUT needs 2^read_bits = " + std::to_string(1 << read_bits) + " entries, got " +
                             std::to_string(lut.size()));
  for (int v : lut)
    if (v > m || v < -m)
      throw std::runtime_error("LLR LUT entry " + std::to_string(v) + " exceeds ch_bits range +/-" + std::to_string(m));
}

// ===========================================================================
// FixedDecoder
// ===========================================================================
FixedDecoder::FixedDecoder(const QcCode& code, const FixedConfig& cfg) : code_(code), cfg_(cfg) {
  if (cfg.nh < 1 || code.z % cfg.nh) throw std::runtime_error("nh must divide z");
  if (cfg.ch_bits < 2 || cfg.app_bits < cfg.ch_bits || cfg.app_bits > 15) throw std::runtime_error("bad app/ch bits");
  if (cfg.c2v_bits < 2 || cfg.c2v_bits > 8 || cfg.c2v_bits > cfg.app_bits) throw std::runtime_error("bad c2v bits");
  if (code.max_row_degree() > 65535) throw std::runtime_error("row degree too large");
  G_ = code.z / cfg.nh;
  wpb_ = code.nb * G_;
  app_max_ = (1 << (cfg.app_bits - 1)) - 1;
  mag_max_ = (1 << (cfg.c2v_bits - 1)) - 1;
  ch_max_ = (1 << (cfg.ch_bits - 1)) - 1;
  app_.assign(size_t(cfg.nh) * wpb_, 0);
  const size_t rows = size_t(code.mb) * code.z;
  m1_.assign(rows, 0);
  m2_.assign(rows, 0);
  sp_.assign(rows, 0);
  idx_.assign(rows, 0);
  edge_off_ = edge_offsets(code);
  sign_.assign(size_t(edge_off_.back()) * code.z, 0);
  const size_t fifo = size_t(code.max_row_degree()) * cfg.nh;
  q_.assign(fifo, 0);
  hd_.assign(fifo, 0);
  lm1_.assign(cfg.nh, 0);
  lm2_.assign(cfg.nh, 0);
  lidx_.assign(cfg.nh, 0);
  lsp_.assign(cfg.nh, 0);
  lpar_.assign(cfg.nh, 0);
  in_llr_.assign(code.n_tx(), 0);
  cfg.schedule.validate(code, cfg.nh);
  const Schedule sch = cfg.schedule.empty() ? Schedule::natural(code, cfg.nh) : cfg.schedule;
  lay_.resize(code.mb);
  for (int l = 0; l < code.mb; ++l)
    for (int e : sch.order[l]) lay_[l].push_back(code.layers[l][e]);
  gstart_ = sch.group_start;
  ob_app_.assign(cfg.nh, 0);
  ob_m1_.assign(cfg.nh, 0);
  ob_m2_.assign(cfg.nh, 0);
  ob_sp_.assign(cfg.nh, 0);
  ob_idx_.assign(cfg.nh, 0);
  set_llr_lut(cfg.llr_lut.empty() ? default_llr_lut(cfg.read_bits, cfg.ch_bits) : cfg.llr_lut);
}

void FixedDecoder::set_llr_lut(const std::vector<int>& lut) {
  check_llr_lut(cfg_.read_bits, cfg_.ch_bits, lut);
  cfg_.llr_lut = lut;
}

DecodeResult FixedDecoder::decode_read(const uint8_t* pattern, std::vector<uint8_t>& hard) {
  const unsigned n = 1u << cfg_.read_bits;
  for (int i = 0; i < code_.n_tx(); ++i) {
    if (pattern[i] >= n) throw std::runtime_error("read pattern exceeds read_bits");
    in_llr_[i] = int8_t(cfg_.llr_lut[pattern[i]]);
  }
  return decode(in_llr_.data(), hard);
}

int FixedDecoder::adjust(int m) const {
  if (cfg_.norm_num > 0) return (m * cfg_.norm_num) >> cfg_.norm_shift;
  return m > cfg_.offset ? m - cfg_.offset : 0;
}

DecodeResult FixedDecoder::decode(const int8_t* llr, std::vector<uint8_t>& hard) {
  const QcCode& q = code_;
  const int z = q.z;
  // Load APP memory with channel LLRs (shortened bits are known zeros -> +max).
  for (int c = 0; c < q.nb; ++c)
    for (int j = 0; j < z; ++j) {
      const int p = c * z + j;
      const int t = q.full_to_tx(p);
      int v = app_max_;
      if (t >= 0) {
        v = llr[t];
        if (v > ch_max_ || v < -ch_max_) throw std::runtime_error("channel LLR exceeds ch_bits");
      }
      app_[size_t(j / G_) * wpb_ + size_t(c) * G_ + (j % G_)] = int16_t(v);
    }
  std::fill(m1_.begin(), m1_.end(), 0);
  std::fill(m2_.begin(), m2_.end(), 0);
  std::fill(sp_.begin(), sp_.end(), 0);
  std::fill(idx_.begin(), idx_.end(), 0);
  std::fill(sign_.begin(), sign_.end(), 0);

  DecodeResult res;
  int clean_run = 0;
  for (int it = 0; it < cfg_.max_iter && !res.converged; ++it) {
    for (int l = 0; l < q.mb; ++l) {
      const bool clean = process_layer(l);
      if (obs_) obs_->layer_done(l, clean);
      ++res.layers;
      if (cfg_.early_term) {
        clean_run = clean ? clean_run + 1 : 0;
        if (clean_run >= q.mb) {
          res.converged = true;
          break;
        }
      }
    }
  }
  hard.resize(q.n_full());
  for (int c = 0; c < q.nb; ++c)
    for (int j = 0; j < z; ++j)
      hard[size_t(c) * z + j] = app_[size_t(j / G_) * wpb_ + size_t(c) * G_ + (j % G_)] < 0;
  return res;
}

bool FixedDecoder::process_layer(int l) {
  const QcCode& q = code_;
  const int z = q.z, nh = cfg_.nh, G = G_;
  const auto& E = lay_[l];
  const int dc = int(E.size());
  const long eoff = edge_off_[l];
  bool clean = true;

  for (int k = 0; k < G; ++k) {
    const int g = (gstart_[l] + k) % G;
    const size_t row0 = size_t(l) * z + g;  // row of lane t = row0 + t*G
    for (int t = 0; t < nh; ++t) {
      lm1_[t] = lm2_[t] = 1 << 20;
      lidx_[t] = 0;
      lsp_[t] = 0;
      lpar_[t] = 0;
    }
    // ---- phase 1: read APP, subtract old C2V, run min tracking ----
    for (int e = 0; e < dc; ++e) {
      const int u = (g + E[e].shift) % z;
      const int rot = u / G;
      const size_t addr = size_t(E[e].col) * G + (u % G);
      uint8_t* sg = &sign_[size_t(eoff + e) * z + g];
      for (int t = 0; t < nh; ++t) {
        int bank = rot + t;
        if (bank >= nh) bank -= nh;
        const int L = app_[size_t(bank) * wpb_ + addr];
        const size_t row = row0 + size_t(t) * G;
        int R = (idx_[row] == e) ? m2_[row] : m1_[row];
        if (sp_[row] ^ sg[size_t(t) * G]) R = -R;
        const int Q = sat_app(L - R);
        q_[size_t(e) * nh + t] = int16_t(Q);
        hd_[size_t(e) * nh + t] = L < 0;
        const uint8_t s = Q < 0;
        int mag = s ? -Q : Q;
        if (mag > mag_max_) mag = mag_max_;
        if (mag < lm1_[t]) {
          lm2_[t] = lm1_[t];
          lm1_[t] = mag;
          lidx_[t] = e;
        } else if (mag < lm2_[t]) {
          lm2_[t] = mag;
        }
        lsp_[t] ^= s;
        lpar_[t] ^= uint8_t(L < 0);
        sg[size_t(t) * G] = s;  // new sign overwrites old (already consumed)
      }
    }
    // ---- commit new compressed C2V state ----
    for (int t = 0; t < nh; ++t) {
      const size_t row = row0 + size_t(t) * G;
      m1_[row] = uint8_t(adjust(lm1_[t]));
      m2_[row] = uint8_t(adjust(lm2_[t]));
      idx_[row] = uint16_t(lidx_[t]);
      sp_[row] = lsp_[t];
      if (lpar_[t]) clean = false;
      if (obs_) ob_m1_[t] = m1_[row], ob_m2_[t] = m2_[row], ob_idx_[t] = idx_[row], ob_sp_[t] = sp_[row];
    }
    if (obs_) obs_->c2v_write(l, k, g, ob_m1_.data(), ob_m2_.data(), ob_idx_.data(), ob_sp_.data());
    // ---- phase 2: APP = Q + R_new, write back ----
    for (int e = 0; e < dc; ++e) {
      const int u = (g + E[e].shift) % z;
      const int rot = u / G;
      const size_t addr = size_t(E[e].col) * G + (u % G);
      const uint8_t* sg = &sign_[size_t(eoff + e) * z + g];
      for (int t = 0; t < nh; ++t) {
        const size_t row = row0 + size_t(t) * G;
        int R = (idx_[row] == e) ? m2_[row] : m1_[row];
        if (sp_[row] ^ sg[size_t(t) * G]) R = -R;
        const int A = sat_app(q_[size_t(e) * nh + t] + R);
        if (uint8_t(A < 0) != hd_[size_t(e) * nh + t]) clean = false;
        int bank = rot + t;
        if (bank >= nh) bank -= nh;
        app_[size_t(bank) * wpb_ + addr] = int16_t(A);
        if (obs_) ob_app_[bank] = int16_t(A);
      }
      if (obs_) obs_->app_write(l, k, e, int(addr), ob_app_.data());
    }
  }
  return clean;
}

// ===========================================================================
// FloatDecoder (same schedule, row by row, double precision)
// ===========================================================================
FloatDecoder::FloatDecoder(const QcCode& code, const FloatConfig& cfg) : code_(code), cfg_(cfg) {
  const size_t rows = size_t(code.mb) * code.z;
  app_.assign(code.n_full(), 0.0);
  m1_.assign(rows, 0);
  m2_.assign(rows, 0);
  sp_.assign(rows, 0);
  idx_.assign(rows, 0);
  edge_off_ = edge_offsets(code);
  sign_.assign(size_t(edge_off_.back()) * code.z, 0);
  q_.assign(code.max_row_degree(), 0);
}

DecodeResult FloatDecoder::decode(const double* llr, std::vector<uint8_t>& hard) {
  const QcCode& q = code_;
  const int z = q.z;
  for (int p = 0; p < q.n_full(); ++p) {
    const int t = q.full_to_tx(p);
    app_[p] = t >= 0 ? llr[t] : 1e6;
  }
  std::fill(m1_.begin(), m1_.end(), 0);
  std::fill(m2_.begin(), m2_.end(), 0);
  std::fill(sp_.begin(), sp_.end(), 0);
  std::fill(idx_.begin(), idx_.end(), 0);
  std::fill(sign_.begin(), sign_.end(), 0);
  auto adj = [&](double m) { return cfg_.beta > 0 ? std::max(m - cfg_.beta, 0.0) : m * cfg_.alpha; };

  DecodeResult res;
  int clean_run = 0;
  for (int it = 0; it < cfg_.max_iter && !res.converged; ++it) {
    for (int l = 0; l < q.mb; ++l) {
      const auto& E = q.layers[l];
      const int dc = int(E.size());
      bool clean = true;
      for (int i = 0; i < z; ++i) {
        const size_t row = size_t(l) * z + i;
        double a1 = 1e300, a2 = 1e300;
        int ai = 0;
        uint8_t asp = 0, par = 0;
        for (int e = 0; e < dc; ++e) {
          const size_t pos = size_t(E[e].col) * z + (i + E[e].shift) % z;
          uint8_t& sg = sign_[size_t(edge_off_[l] + e) * z + i];
          double R = (idx_[row] == e) ? m2_[row] : m1_[row];
          if (sp_[row] ^ sg) R = -R;
          const double Q = app_[pos] - R;
          q_[e] = Q;
          par ^= uint8_t(app_[pos] < 0);
          const uint8_t s = Q < 0;
          const double mag = std::fabs(Q);
          if (mag < a1) {
            a2 = a1;
            a1 = mag;
            ai = e;
          } else if (mag < a2) {
            a2 = mag;
          }
          asp ^= s;
          sg = s;
        }
        m1_[row] = adj(a1);
        m2_[row] = adj(a2);
        idx_[row] = uint16_t(ai);
        sp_[row] = asp;
        if (par) clean = false;
        for (int e = 0; e < dc; ++e) {
          const size_t pos = size_t(E[e].col) * z + (i + E[e].shift) % z;
          double R = (ai == e) ? m2_[row] : m1_[row];
          if (asp ^ sign_[size_t(edge_off_[l] + e) * z + i]) R = -R;
          const double A = q_[e] + R;
          if ((A < 0) != (app_[pos] < 0)) clean = false;
          app_[pos] = A;
        }
      }
      ++res.layers;
      if (cfg_.early_term) {
        clean_run = clean ? clean_run + 1 : 0;
        if (clean_run >= q.mb) {
          res.converged = true;
          break;
        }
      }
    }
  }
  hard.resize(q.n_full());
  for (int p = 0; p < q.n_full(); ++p) hard[p] = app_[p] < 0;
  return res;
}

// ===========================================================================
std::string hw_report(const QcCode& q, const FixedConfig& cfg, double fclk_mhz, double avg_iter, int lat,
                      const PipeStats* sched) {
  const int G = q.z / cfg.nh;
  long cyc_ideal = 0, cyc_drain = 0;
  for (const auto& l : q.layers) {
    cyc_ideal += long(l.size()) * G;
    cyc_drain += long(l.size()) * G + long(l.size()) + lat - 1;  // write->read visibility 1 cycle
  }
  const long rows = long(q.mb) * q.z;
  const int idxb = clog2(q.max_row_degree());
  const int magb = cfg.c2v_bits - 1;
  const double app_bits = double(q.n_full()) * cfg.app_bits;
  const double rec_bits = double(rows) * (2 * magb + idxb + 1);
  const double sgn_bits = double(q.edges());
  const double fifo_bits = 2.0 * q.max_row_degree() * cfg.nh * cfg.app_bits;
  const double in_bits = double(q.n_tx()) * cfg.read_bits;
  auto kb = [](double b) { return b / 1024.0; };
  auto tput = [&](long cyc, double it) { return q.info_bits * fclk_mhz * 1e6 / (cyc * it) / 8e6; };  // MB/s

  std::ostringstream os;
  os.setf(std::ios::fixed);
  os.precision(1);
  os << "Decoder architecture estimate (Nh=" << cfg.nh << ", G=z/Nh=" << G << ")\n"
     << "  CN lanes                  : " << cfg.nh << " serial min-sum units\n"
     << "  rotators                  : 2 x (" << cfg.nh << " x " << cfg.app_bits << "b, " << clog2(cfg.nh)
     << " stages)\n"
     << "  APP RAM                   : " << cfg.nh << " banks x " << q.nb * G << " x " << cfg.app_bits << "b = "
     << kb(app_bits) << " Kib\n"
     << "  C2V record RAM            : " << rows << " x " << (2 * magb + idxb + 1) << "b = " << kb(rec_bits)
     << " Kib\n"
     << "  C2V sign RAM              : " << q.edges() << " x 1b = " << kb(sgn_bits) << " Kib\n"
     << "  Q FIFO (double-buffered)  : " << kb(fifo_bits) << " Kib\n"
     << "  input LLR LUT             : " << (1 << cfg.read_bits) << " x " << cfg.ch_bits << "b registers\n"
     << "  input read buffer (opt.)  : " << kb(in_bits) << " Kib (" << cfg.read_bits << " b/bit)\n"
     << "  total storage             : " << kb(app_bits + rec_bits + sgn_bits + fifo_bits) << " Kib (+"
     << kb(in_bits) << " input buffer)\n"
     << "  cycles / iteration        : " << cyc_ideal << " (fully overlapped)  .. " << cyc_drain
     << " (pipeline drained every layer, latency " << lat << ")\n";
  os.precision(0);
  os << "  info throughput @" << fclk_mhz << " MHz : ";
  os.precision(1);
  os << tput(cyc_ideal, avg_iter) << " .. " << tput(cyc_drain, avg_iter) << " MB/s at " << avg_iter
     << " avg iterations; " << tput(cyc_ideal, cfg.max_iter) << " MB/s worst case (" << cfg.max_iter << " it)\n";
  if (sched) {
    os << "  scheduled pipeline        : " << sched->summary() << "\n"
       << "  scheduled throughput      : " << tput(sched->cycles_per_iter, avg_iter) << " MB/s at " << avg_iter
       << " avg iterations, " << tput(sched->cycles_per_iter, cfg.max_iter) << " MB/s at " << cfg.max_iter << " it\n";
  }
  return os.str();
}

}  // namespace qcldpc
