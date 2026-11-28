#include "qcldpc/encoder.hpp"

#include <stdexcept>

namespace qcldpc {

namespace {
// dst[i] ^= src[(i + s) % z]
inline void rot_xor(uint8_t* dst, const uint8_t* src, int s, int z) {
  for (int i = 0; i < z; ++i) {
    int k = i + s;
    if (k >= z) k -= z;
    dst[i] ^= src[k];
  }
}
}  // namespace

std::vector<uint8_t> Encoder::encode(const std::vector<uint8_t>& info) const {
  const QcCode& q = code_;
  const int z = q.z;
  if (int(info.size()) != q.info_bits) throw std::runtime_error("encode: wrong info length");
  std::vector<uint8_t> cw(q.n_full(), 0);
  for (int i = 0; i < q.info_bits; ++i) cw[i] = info[i] & 1;

  // 1. Info-part syndrome per block row.
  std::vector<uint8_t> lam(size_t(q.mb) * z, 0);
  for (int r = 0; r < q.mb; ++r)
    for (const Edge& e : q.layers[r])
      if (e.col < q.kb) rot_xor(&lam[size_t(r) * z], &cw[size_t(e.col) * z], e.shift, z);

  // 2. p0 = rot(sum lambda, -s_mid).
  std::vector<uint8_t> sum(z, 0);
  for (int r = 0; r < q.mb; ++r) rot_xor(sum.data(), &lam[size_t(r) * z], 0, z);
  uint8_t* p0 = &cw[size_t(q.kb) * z];
  rot_xor(p0, sum.data(), (z - q.p0_s_mid) % z, z);

  // 3. Accumulate the dual-diagonal parities.
  auto P = [&](int j) { return &cw[size_t(q.kb + j) * z]; };
  rot_xor(P(1), &lam[0], 0, z);
  rot_xor(P(1), p0, q.p0_s_end, z);
  for (int r = 1; r <= q.mb - 2; ++r) {
    uint8_t* nxt = P(r + 1);
    rot_xor(nxt, &lam[size_t(r) * z], 0, z);
    rot_xor(nxt, P(r), 0, z);
    if (r == q.x_row) rot_xor(nxt, p0, q.p0_s_mid, z);
  }
  return cw;
}

std::vector<uint8_t> to_tx(const QcCode& code, const std::vector<uint8_t>& full) {
  std::vector<uint8_t> tx(code.n_tx());
  for (int t = 0; t < code.n_tx(); ++t) tx[t] = full[code.tx_to_full(t)];
  return tx;
}

}  // namespace qcldpc
