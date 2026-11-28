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
  if (cfg.kind == ChannelConfig::BSC) {
    if (param <= 0 || param >= 0.5) throw std::runtime_error("BSC p must be in (0, 0.5)");
    raw_ber_ = param;
    return;
  }
  const double ebn0 = std::pow(10.0, param / 10.0);
  sigma_ = std::sqrt(1.0 / (2.0 * rate * ebn0));
  raw_ber_ = Phi(-1.0 / sigma_);
  if (cfg.soft_bits > 0) {
    const int nthr = (1 << cfg.soft_bits) - 1;
    const double step = cfg.step_sigma * sigma_;
    for (int k = 0; k < nthr; ++k) thr_.push_back((k - (nthr - 1) / 2.0) * step);
    double maxabs = 0;
    for (int b = 0; b <= nthr; ++b) {
      const double lo = b == 0 ? -INFINITY : thr_[b - 1];
      const double hi = b == nthr ? INFINITY : thr_[b];
      // P(bin | x=+1) and P(bin | x=-1)
      const double p0 = Phi((hi - 1) / sigma_) - Phi((lo - 1) / sigma_);
      const double p1 = Phi((hi + 1) / sigma_) - Phi((lo + 1) / sigma_);
      const double L = std::log(std::max(p0, 1e-300) / std::max(p1, 1e-300));
      bin_llr_.push_back(L);
      maxabs = std::max(maxabs, std::fabs(L));
    }
    scale_ = cfg.llr_scale > 0 ? cfg.llr_scale : ch_max_ / maxabs;
    for (double L : bin_llr_) bin_q_.push_back(clampi(std::lround(L * scale_), ch_max_));
  } else {
    // Unquantised: auto scale saturates at |y| = 2.
    scale_ = cfg.llr_scale > 0 ? cfg.llr_scale : ch_max_ / (4.0 / (sigma_ * sigma_));
  }
}

void Channel::transmit(const uint8_t* bits, int n, std::mt19937_64& rng, int8_t* q, double* d) const {
  if (cfg_.kind == ChannelConfig::BSC) {
    std::bernoulli_distribution flip(param_);
    const int m = cfg_.hard_llr > 0 ? std::min(cfg_.hard_llr, ch_max_) : ch_max_;
    const double L = std::log((1 - param_) / param_);
    for (int i = 0; i < n; ++i) {
      const int b = bits[i] ^ int(flip(rng));
      if (q) q[i] = int8_t(b ? -m : m);
      if (d) d[i] = b ? -L : L;
    }
    return;
  }
  std::normal_distribution<double> noise(0.0, sigma_);
  for (int i = 0; i < n; ++i) {
    const double y = (bits[i] ? -1.0 : 1.0) + noise(rng);
    if (!thr_.empty()) {
      const int bin = int(std::upper_bound(thr_.begin(), thr_.end(), y) - thr_.begin());
      if (q) q[i] = int8_t(bin_q_[bin]);
      if (d) d[i] = bin_llr_[bin];
    } else {
      const double L = 2.0 * y / (sigma_ * sigma_);
      if (q) q[i] = int8_t(clampi(std::lround(L * scale_), ch_max_));
      if (d) d[i] = L;
    }
  }
}

std::string Channel::describe() const {
  std::ostringstream os;
  if (cfg_.kind == ChannelConfig::BSC) {
    os << "BSC p=" << param_;
  } else {
    os << "AWGN Eb/N0=" << param_ << "dB sigma=" << sigma_ << " rawBER=" << raw_ber_;
    if (!bin_q_.empty()) {
      os << " soft" << cfg_.soft_bits << " LLR LUT[";
      for (size_t i = 0; i < bin_q_.size(); ++i) os << (i ? "," : "") << bin_q_[i];
      os << "]";
    }
  }
  return os.str();
}

}  // namespace qcldpc
