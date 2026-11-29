#include "qcldpc/channel.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <stdexcept>

namespace qcldpc {

namespace {
double Phi(double x) { return 0.5 * std::erfc(-x / std::sqrt(2.0)); }
int clampi(long v, int m) { return int(v > m ? m : (v < -m ? -m : v)); }
}  // namespace

Channel::Channel(const ChannelConfig& cfg, double param, double rate) : cfg_(cfg), param_(param) {
  ch_max_ = (1 << (cfg.ch_bits - 1)) - 1;
  if (cfg.read_bits < 0 || cfg.read_bits > 4) throw std::runtime_error("read_bits must be 0..4");
  if (cfg.kind == ChannelConfig::BSC) {
    if (param <= 0 || param >= 0.5) throw std::runtime_error("BSC p must be in (0, 0.5)");
    if (cfg.read_bits != 1) throw std::runtime_error("BSC channel is a hard read: read_bits must be 1");
    raw_ber_ = param;
    const double L = std::log((1 - param) / param);
    const int m = cfg.hard_llr > 0 ? std::min(cfg.hard_llr, ch_max_) : ch_max_;
    lut_d_ = {L, -L};
    lut_q_ = {m, -m};
    return;
  }
  const double ebn0 = std::pow(10.0, param / 10.0);
  sigma_ = std::sqrt(1.0 / (2.0 * rate * ebn0));
  raw_ber_ = Phi(-1.0 / sigma_);
  if (cfg.read_bits == 0) return;
  const int nlev = 1 << cfg.read_bits, nthr = nlev - 1;
  const double step = cfg.step_sigma * sigma_;
  for (int k = 0; k < nthr; ++k) thr_.push_back((k - (nthr - 1) / 2.0) * step);
  lut_d_.assign(nlev, 0.0);
  double maxabs = 0;
  for (int b = 0; b < nlev; ++b) {  // b = voltage bin, ascending
    const double lo = b == 0 ? -INFINITY : thr_[b - 1];
    const double hi = b == nthr ? INFINITY : thr_[b];
    const double p0 = Phi((hi - 1) / sigma_) - Phi((lo - 1) / sigma_);  // P(bin | bit 0, x=+1)
    const double p1 = Phi((hi + 1) / sigma_) - Phi((lo + 1) / sigma_);  // P(bin | bit 1, x=-1)
    const double L = std::log(std::max(p0, 1e-300) / std::max(p1, 1e-300));
    lut_d_[nthr - b] = L;  // pattern = nthr - bin
    maxabs = std::max(maxabs, std::fabs(L));
  }
  const double scale = cfg.llr_scale > 0 ? cfg.llr_scale : ch_max_ / maxabs;
  for (double L : lut_d_) lut_q_.push_back(clampi(std::lround(L * scale), ch_max_));
}

void Channel::transmit(const uint8_t* bits, int n, std::mt19937_64& rng, uint8_t* pat, double* d) const {
  if (cfg_.kind == ChannelConfig::BSC) {
    std::bernoulli_distribution flip(param_);
    for (int i = 0; i < n; ++i) {
      const int b = bits[i] ^ int(flip(rng));
      if (pat) pat[i] = uint8_t(b);
      if (d) d[i] = lut_d_[b];
    }
    return;
  }
  if (pat && thr_.empty()) throw std::runtime_error("unquantised AWGN (read_bits 0) has no read patterns");
  const int nthr = int(thr_.size());
  std::normal_distribution<double> noise(0.0, sigma_);
  for (int i = 0; i < n; ++i) {
    const double y = (bits[i] ? -1.0 : 1.0) + noise(rng);
    if (nthr) {
      const int bin = int(std::upper_bound(thr_.begin(), thr_.end(), y) - thr_.begin());
      if (pat) pat[i] = uint8_t(nthr - bin);
      if (d) d[i] = lut_d_[nthr - bin];
    } else if (d) {
      d[i] = 2.0 * y / (sigma_ * sigma_);
    }
  }
}

std::string Channel::describe() const {
  std::ostringstream os;
  if (cfg_.kind == ChannelConfig::BSC) {
    os << "BSC p=" << param_ << " hard read";
  } else {
    os << "AWGN Eb/N0=" << param_ << "dB sigma=" << sigma_ << " rawBER=" << raw_ber_;
    if (cfg_.read_bits) os << " " << cfg_.read_bits << "-bit read";
    else os << " unquantised";
  }
  if (!lut_q_.empty()) {
    os << " (matched-LUT reference [";
    for (size_t i = 0; i < lut_q_.size(); ++i) os << (i ? "," : "") << lut_q_[i];
    os << "])";
  }
  return os.str();
}

}  // namespace qcldpc
