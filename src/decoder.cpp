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
  if (read_bits == 3) {  // tuned shape: weakest level 2/15 of max, not linear
    const double shape[4] = {15, 10, 6, 2};
    for (int p = 0; p < 4; ++p) {
      lut[p] = std::max(1, int(std::lround(m * shape[p] / 15.0)));
      lut[n - 1 - p] = -lut[p];
    }
    return lut;
  }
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
  for (auto* v : {&ln_L_, &ln_A_, &ln_r1_, &ln_r2_, &ln_ri_, &ln_rs_}) v->assign(cfg.nh, 0);
  in_llr_.assign(code.n_tx(), 0);
  cfg.schedule.validate(code, cfg.nh);
  const Schedule sch = cfg.schedule.empty() ? Schedule::natural(code, cfg.nh) : cfg.schedule;
  lay_.resize(code.mb);
  for (int l = 0; l < code.mb; ++l)
    for (int e : sch.order[l]) lay_[l].push_back(code.layers[l][e]);
  gstart_ = sch.group_start;
  col_edges_.assign(code.nb, {});
  for (int l = 0; l < code.mb; ++l)
    for (const Edge& e : code.layers[l]) col_edges_[e.col].push_back({l, e.shift});
  col_flip_.assign(code.nb, 0);
  ok_.assign(code.mb, 0);
  failed_.assign(code.mb, 0);
  wpar_.assign(cfg.nh, 0);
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
      app_[(size_t(c) * G_ + (j % G_)) * cfg_.nh + size_t(j / G_)] = int16_t(v);
    }
  std::fill(m1_.begin(), m1_.end(), 0);
  std::fill(m2_.begin(), m2_.end(), 0);
  std::fill(sp_.begin(), sp_.end(), 0);
  std::fill(idx_.begin(), idx_.end(), 0);
  std::fill(sign_.begin(), sign_.end(), 0);

  DecodeResult res;
  et_init();
  const int limit = cfg_.iter_limit();
  for (int it = 0; it < limit && !res.converged; ++it) {
    for (int l = 0; l < q.mb; ++l) {
      const bool clean = process_layer(l);
      const bool done = et_after_layer(l, clean, res);
      // Observer sees the per-layer ET flag of the active rule.
      if (obs_) obs_->layer_done(l, cfg_.et_mode == EtMode::Sweep || cfg_.et_mode == EtMode::Syndrome ? clean : layer_wok_);
      ++res.layers;
      if (cfg_.early_term && done) {
        res.converged = true;
        break;
      }
    }
  }
  if (!res.converged && cfg_.chain_fix) res.converged = chain_fix(res);
  hard.resize(q.n_full());
  for (int c = 0; c < q.nb; ++c)
    for (int j = 0; j < z; ++j)
      hard[size_t(c) * z + j] = app_[(size_t(c) * G_ + (j % G_)) * cfg_.nh + size_t(j / G_)] < 0;
  return res;
}

void FixedDecoder::et_init() {
  clean_run_ = 0;
  std::fill(ok_.begin(), ok_.end(), 0);
  std::fill(failed_.begin(), failed_.end(), 0);
  n_ok_ = 0;
  check_armed_ = false;
  if (cfg_.et_mode != EtMode::Syndrome) return;
  // Oracle: syndrome of the channel hard decisions.
  const QcCode& q = code_;
  const int z = q.z;
  syn_.assign(size_t(q.mb) * z, 0);
  for (int l = 0; l < q.mb; ++l)
    for (const Edge& e : q.layers[l])
      for (int i = 0; i < z; ++i) {
        const int j = (i + e.shift) % z;
        syn_[size_t(l) * z + i] ^= uint8_t(app_[(size_t(e.col) * G_ + (j % G_)) * cfg_.nh + size_t(j / G_)] < 0);
      }
  unsat_ = 0;
  for (uint8_t s : syn_) unsat_ += s;
}

bool FixedDecoder::layer_satisfied(int l) const {
  const QcCode& q = code_;
  const int z = q.z;
  for (int i = 0; i < z; ++i) {
    uint8_t par = 0;
    for (const Edge& e : q.layers[l]) {
      const int j = (i + e.shift) % z;
      par ^= uint8_t(app_[(size_t(e.col) * G_ + (j % G_)) * cfg_.nh + size_t(j / G_)] < 0);
    }
    if (par) return false;
  }
  return true;
}

bool FixedDecoder::chain_fix(DecodeResult& res) {
  const QcCode& q = code_;
  const int z = q.z, nh = cfg_.nh;
  auto at = [&](int c, int j) -> int16_t& { return app_[(size_t(c) * G_ + (j % G_)) * nh + size_t(j / G_)]; };
  // Sweep 1: unsatisfied rows.
  res.post_sweeps += 1;
  std::vector<std::pair<int, int>> unsat;  // (layer, row offset)
  for (int l = 0; l < q.mb; ++l)
    for (int i = 0; i < z; ++i) {
      uint8_t par = 0;
      for (const Edge& e : q.layers[l]) par ^= uint8_t(at(e.col, (i + e.shift) % z) < 0);
      if (par) {
        if (int(unsat.size()) >= cfg_.chain_fix_max_unsat) return false;
        unsat.push_back({l, i});
      }
    }
  if (unsat.empty()) return false;  // nothing to fix (not converged only by iteration limit)
  // Column kb (weight 3, rows 0 / x_row / mb-1 with shifts s) also belongs to
  // the parity part: a residual may include one of its bits. Candidates: no
  // kb bit, or the kb bit u = (i + s) mod z implied by an unsatisfied row in
  // one of its layers.
  const auto& kbe = col_edges_[q.kb];
  std::vector<int> cand = {-1};
  for (const auto& r : unsat)
    for (const auto& le : kbe)
      if (le.first == r.first) {
        const int u = (r.second + le.second) % z;
        if (std::find(cand.begin(), cand.end(), u) == cand.end()) cand.push_back(u);
      }
  for (int u : cand) {
    // Rows still to explain after flipping kb bit u: toggle its rows.
    std::vector<std::vector<int>> by_off(z);  // offset -> layers, ascending
    std::vector<std::pair<int, int>> rows = unsat;
    if (u >= 0)
      for (const auto& le : kbe) {
        const std::pair<int, int> r = {le.first, (u - le.second + z) % z};
        auto it = std::find(rows.begin(), rows.end(), r);
        if (it != rows.end()) rows.erase(it);
        else rows.push_back(r);
      }
    for (const auto& r : rows) by_off[r.second].push_back(r.first);
    bool even = true;
    for (auto& v : by_off) {
      std::sort(v.begin(), v.end());
      even = even && !(v.size() & 1);
    }
    if (!even) continue;
    // Flip: kb bit u, and the chain segment between each pair of rows a < b
    // at offset t (parity columns kb+a+1 .. kb+b; column kb+j has rows j-1, j).
    std::vector<std::pair<int, int>> flipped;
    if (u >= 0) flipped.push_back({q.kb, u});
    for (int t = 0; t < z; ++t)
      for (size_t k = 0; k + 1 < by_off[t].size(); k += 2)
        for (int j = by_off[t][k] + 1; j <= by_off[t][k + 1]; ++j) flipped.push_back({q.kb + j, t});
    // Flip the hard decision: v -> -v, and 0 (hard 0) -> -1 (hard 1).
    std::vector<int16_t> old;
    for (const auto& f : flipped) {
      int16_t& v = at(f.first, f.second);
      old.push_back(v);
      v = int16_t(v == 0 ? -1 : -v);
    }
    // Sweep 2: accept only a codeword.
    res.post_sweeps += 1;
    bool ok = true;
    for (int l = 0; l < q.mb && ok; ++l) ok = layer_satisfied(l);
    if (ok) {
      res.chain_fix = 1;
      if (obs_)
        for (const auto& f : flipped) obs_->post_flip(f.first * G_ + f.second % G_, f.second / G_);
      return true;
    }
    for (size_t i = 0; i < flipped.size(); ++i) at(flipped[i].first, flipped[i].second) = old[i];  // undo
  }
  return false;
}

long DecodeResult::cycles(const QcCode& q, int nh, int latency) const {
  const int G = q.z / nh;
  const long per_layer = q.edges() / q.z * G / q.mb;  // average dc * G (exact enough for costing)
  return long(layers + check_layers + post_sweeps * q.mb) * per_layer + long(checks) * (q.max_row_degree() + latency);
}

bool FixedDecoder::et_after_layer(int l, bool clean, DecodeResult& res) {
  const QcCode& q = code_;
  switch (cfg_.et_mode) {
    case EtMode::Sweep:
      clean_run_ = clean ? clean_run_ + 1 : 0;
      return clean_run_ >= q.mb;
    case EtMode::Flags:
    case EtMode::FlagsCheck: {
      const bool quiet = flip_cols_.empty();
      for (int c : flip_cols_) {
        for (const auto& le : col_edges_[c])
          if (le.first != l) {
            if (ok_[le.first]) ok_[le.first] = 0, --n_ok_;
            failed_[le.first] = 0;
          }
        col_flip_[c] = 0;
      }
      flip_cols_.clear();
      if (layer_wok_ != bool(ok_[l])) n_ok_ += layer_wok_ ? 1 : -1;
      ok_[l] = layer_wok_;
      failed_[l] = 0;
      if (n_ok_ == q.mb) return true;
      if (cfg_.et_mode != EtMode::FlagsCheck) return false;
      if (check_armed_) {  // armed after the previous layer: check now, before layer l+1
        check_armed_ = false;
        chk_layers_.clear();
        chk_pass_.clear();
        for (int x = 0; x < q.mb; ++x)
          if (!ok_[x] && !failed_[x]) {
            const bool pass = layer_satisfied(x);
            chk_layers_.push_back(x);
            chk_pass_.push_back(pass);
            if (pass) ok_[x] = 1, ++n_ok_;
            else failed_[x] = 1;
          }
        if (!chk_layers_.empty()) {
          ++res.checks;
          res.check_layers += int(chk_layers_.size());
          if (obs_) obs_->et_check(res.layers + 1, chk_layers_, chk_pass_);
        }
        if (n_ok_ == q.mb) return true;
      }
      if (quiet && q.mb - n_ok_ <= cfg_.et_check_max) check_armed_ = true;
      return false;
    }
    case EtMode::Syndrome: {
      const int z = q.z;
      for (int p : flip_bits_) {
        const int c = p / z, j = p % z;
        for (const auto& le : col_edges_[c]) {
          uint8_t& s = syn_[size_t(le.first) * z + (j - le.second + z) % z];
          s ^= 1;
          unsat_ += s ? 1 : -1;
        }
      }
      flip_bits_.clear();
      return unsat_ == 0;
    }
  }
  return false;
}

bool FixedDecoder::process_layer(int l) {
  // Bit-exact model of one layer. Lane arrays are contiguous and the lane loops
  // are branchless so the compiler can vectorise them; the arithmetic is the
  // RTL's (see decoder.hpp).
  const QcCode& q = code_;
  const int z = q.z, nh = cfg_.nh, G = G_;
  const auto& E = lay_[l];
  const int dc = int(E.size());
  const long eoff = edge_off_[l];
  bool clean = true;
  layer_wok_ = true;
  const bool track_flips = cfg_.et_mode != EtMode::Sweep;
  const int amax = app_max_, mmax = mag_max_;
  int16_t* Lb = ln_L_.data();
  int16_t* Ab = ln_A_.data();
  int16_t *r1 = ln_r1_.data(), *r2 = ln_r2_.data(), *ri = ln_ri_.data(), *rs = ln_rs_.data();
  int16_t *m1 = lm1_.data(), *m2 = lm2_.data(), *mi = lidx_.data(), *ms = lsp_.data(), *mp = lpar_.data();
  int16_t* wp = wpar_.data();

  for (int k = 0; k < G; ++k) {
    const int g = (gstart_[l] + k) % G;
    const size_t row0 = (size_t(l) * G + g) * nh;  // storage index of lane t = row0 + t (row l*z + g + t*G)
    for (int t = 0; t < nh; ++t) {  // old compressed C2V record of each lane
      r1[t] = m1_[row0 + t];
      r2[t] = m2_[row0 + t];
      ri[t] = int16_t(idx_[row0 + t]);
      rs[t] = sp_[row0 + t];
      m1[t] = m2[t] = 0x7fff;
      mi[t] = ms[t] = mp[t] = 0;
    }
    // ---- phase 1: read APP, subtract old C2V, run min tracking ----
    for (int e = 0; e < dc; ++e) {
      const int u = (g + E[e].shift) % z;
      const int rot = u / G;
      const size_t addr = size_t(E[e].col) * G + (u % G);
      const int16_t* w = &app_[addr * nh];  // bank b at w[b]; lane t reads bank (rot + t) mod nh
      std::copy(w + rot, w + nh, Lb);
      std::copy(w, w + rot, Lb + (nh - rot));
      uint8_t* sg = &sign_[(size_t(eoff + e) * G + g) * nh];
      int16_t* qe = &q_[size_t(e) * nh];
      uint8_t* he = &hd_[size_t(e) * nh];
      const int16_t ee = int16_t(e);
      for (int t = 0; t < nh; ++t) {
        const int L = Lb[t];
        int R = ri[t] == ee ? r2[t] : r1[t];
        R = (rs[t] ^ sg[t]) ? -R : R;
        int Q = L - R;
        Q = Q > amax ? amax : (Q < -amax ? -amax : Q);
        qe[t] = int16_t(Q);
        he[t] = uint8_t(L < 0);
        const int s = Q < 0;
        int mag = s ? -Q : Q;
        mag = mag > mmax ? mmax : mag;
        const int a1 = m1[t], a2 = m2[t];
        const bool lt1 = mag < a1;  // strict: the first minimum wins
        m2[t] = int16_t(lt1 ? a1 : (mag < a2 ? mag : a2));
        m1[t] = int16_t(lt1 ? mag : a1);
        mi[t] = lt1 ? ee : mi[t];
        ms[t] = int16_t(ms[t] ^ s);
        mp[t] = int16_t(mp[t] ^ (L < 0));
        sg[t] = uint8_t(s);  // new sign overwrites old (already consumed)
      }
    }
    // ---- commit new compressed C2V state (the lane record arrays now hold it) ----
    int par_any = 0;
    for (int t = 0; t < nh; ++t) {
      const size_t row = row0 + size_t(t);
      r1[t] = int16_t(adjust(m1[t]));
      r2[t] = int16_t(adjust(m2[t]));
      ri[t] = mi[t];
      rs[t] = ms[t];
      m1_[row] = uint8_t(r1[t]);
      m2_[row] = uint8_t(r2[t]);
      idx_[row] = uint16_t(ri[t]);
      sp_[row] = uint8_t(rs[t]);
      par_any |= mp[t];
    }
    if (par_any) clean = false;
    if (obs_) {
      for (int t = 0; t < nh; ++t)
        ob_m1_[t] = uint8_t(r1[t]), ob_m2_[t] = uint8_t(r2[t]), ob_idx_[t] = uint16_t(ri[t]), ob_sp_[t] = uint8_t(rs[t]);
      obs_->c2v_write(l, k, g, ob_m1_.data(), ob_m2_.data(), ob_idx_.data(), ob_sp_.data());
    }
    // ---- phase 2: APP = Q + R_new, write back ----
    std::fill(wpar_.begin(), wpar_.end(), int16_t(0));
    for (int e = 0; e < dc; ++e) {
      const int u = (g + E[e].shift) % z;
      const int rot = u / G;
      const size_t addr = size_t(E[e].col) * G + (u % G);
      const uint8_t* sg = &sign_[(size_t(eoff + e) * G + g) * nh];
      const int16_t* qe = &q_[size_t(e) * nh];
      const uint8_t* he = &hd_[size_t(e) * nh];
      const int16_t ee = int16_t(e);
      int any_flip = 0;
      for (int t = 0; t < nh; ++t) {
        int R = ri[t] == ee ? r2[t] : r1[t];
        R = (rs[t] ^ sg[t]) ? -R : R;
        int A = qe[t] + R;
        A = A > amax ? amax : (A < -amax ? -amax : A);
        Ab[t] = int16_t(A);
        const int neg = A < 0;
        any_flip |= neg ^ he[t];
        wp[t] = int16_t(wp[t] ^ neg);
      }
      int16_t* w = &app_[addr * nh];
      std::copy(Ab, Ab + (nh - rot), w + rot);
      std::copy(Ab + (nh - rot), Ab + nh, w);
      if (any_flip) {
        clean = false;
        if (track_flips) {
          const int c = E[e].col;
          if (!col_flip_[c]) col_flip_[c] = 1, flip_cols_.push_back(c);
          if (cfg_.et_mode == EtMode::Syndrome)
            for (int t = 0; t < nh; ++t)
              if (uint8_t(Ab[t] < 0) != he[t]) {
                const int bank = (rot + t) % nh;
                flip_bits_.push_back(c * z + bank * G + int(u % G));
              }
        }
      }
      if (obs_) obs_->app_write(l, k, e, int(addr), w);
    }
    for (int t = 0; t < nh; ++t)
      if (wp[t]) layer_wok_ = false;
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
     << " avg iterations; " << tput(cyc_ideal, cfg.iter_limit()) << " MB/s worst case (" << cfg.iter_limit()
     << " it)\n";
  if (sched) {
    os << "  scheduled pipeline        : " << sched->summary() << "\n"
       << "  scheduled throughput      : " << tput(sched->cycles_per_iter, avg_iter) << " MB/s at " << avg_iter
       << " avg iterations, " << tput(sched->cycles_per_iter, cfg.iter_limit()) << " MB/s at " << cfg.iter_limit()
       << " it\n";
  }
  return os.str();
}

}  // namespace qcldpc
