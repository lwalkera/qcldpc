#include "qcldpc/fpga.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>

namespace qcldpc {

namespace {

int clog2(long v) {
  int b = 0;
  while ((1L << b) < v) ++b;
  return b;
}

struct Shape {
  long depth;
  int width;
  double cost;  // RAMB36 units
};

// 7-series block RAM aspect ratios usable as simple dual-port RAM.
const Shape kShapes[] = {
    {32768, 1, 1.0}, {16384, 2, 1.0}, {8192, 4, 1.0}, {4096, 9, 1.0}, {2048, 18, 1.0}, {1024, 36, 1.0}, {512, 72, 1.0},
    {16384, 1, 0.5}, {8192, 2, 0.5},  {4096, 4, 0.5}, {2048, 9, 0.5}, {1024, 18, 0.5}, {512, 36, 0.5},
};

BramItem tile(const std::string& name, long depth, int width) {
  BramItem it;
  it.name = name;
  it.depth = depth;
  it.width = width;
  it.bram36 = 1e18;
  for (const Shape& s : kShapes) {
    const long rows = (depth + s.depth - 1) / s.depth, cols = (width + s.width - 1) / s.width;
    const double c = double(rows * cols) * s.cost;
    if (c < it.bram36 - 1e-9) {
      it.bram36 = c;
      std::ostringstream os;
      os << rows << " x " << cols << " of " << s.depth << "x" << s.width << (s.cost < 1 ? " (18K)" : "");
      it.shape = os.str();
    }
  }
  return it;
}

// Part name, RAMB36E1 count, LUTs (DS180, 7 Series FPGAs Data Sheet: Overview).
struct Part {
  const char* name;
  int bram36;
  int luts;
};
const Part kParts[] = {
    {"XC7A35T", 50, 20800},   {"XC7A50T", 75, 32600},   {"XC7A75T", 105, 47200},  {"XC7A100T", 135, 63400},
    {"XC7A200T", 365, 134600}, {"XC7K70T", 135, 41000},  {"XC7K160T", 325, 101400}, {"XC7K325T", 445, 203800},
    {"XC7K410T", 795, 254200},
};

}  // namespace

std::vector<BramItem> bram7_map(const QcCode& q, const FixedConfig& cfg, int qbufs) {
  const int nh = cfg.nh, G = q.z / nh;
  const long circ = q.base_edges();
  const int rec = 2 * (cfg.c2v_bits - 1) + clog2(q.max_row_degree()) + 1;
  std::vector<BramItem> v;
  v.push_back(tile("APP", long(q.nb) * G, nh * cfg.app_bits));
  v.push_back(tile("Q FIFO (+ read hard dec.)", long(qbufs) * q.max_row_degree(), nh * (cfg.app_bits + 1)));
  v.push_back(tile("C2V signs", circ * G, nh));
  {
    // Full width, or time-multiplexed through a narrower port: a group's
    // record word is read and written once per dc >= min_deg cycles.
    const long words = long(q.mb) * G;
    const int full = nh * rec;
    BramItem best = tile("C2V records", words, full);
    const int max_beats = std::max(1, q.min_row_degree() - 2);
    for (int w : {9, 18, 36, 72}) {
      const int beats = (full + w - 1) / w;
      if (beats > max_beats) continue;
      BramItem t = tile("C2V records", words * beats, w);
      if (t.bram36 < best.bram36 - 1e-9) {
        t.shape += ", " + std::to_string(beats) + " beats/group";
        best = t;
      }
    }
    v.push_back(best);
  }
  // Page buffers as the RTL builds them (qcldpc_dec_top, 64-bit streams): the
  // input FIFO holds one page of read patterns ({read mode, tlast, data} per
  // beat), the output FIFO one decoded page plus its status beat ({tlast, data}).
  const int dw = 64;
  const long in_beats = (long(q.n_tx()) * cfg.read_bits + dw - 1) / dw;
  v.push_back(tile("input FIFO (" + std::to_string(cfg.read_bits) + "-bit page)", in_beats, dw + 4));   // + tlast + command
  v.push_back(tile("output FIFO (page + status)", (long(q.info_bits) + dw - 1) / dw + 1, dw + 1));
  v.push_back(tile("schedule ROM", circ, 1 + std::max(1, clog2(q.nb)) + std::max(1, clog2(q.z))));
  return v;
}

std::string fpga7_report(const QcCode& q, const FixedConfig& cfg, int qbufs) {
  const auto items = bram7_map(q, cfg, qbufs);
  std::ostringstream os;
  os.setf(std::ios::fixed);
  os.precision(1);
  double total = 0;
  os << "AMD 7-series block RAM (Nh=" << cfg.nh << ", simple dual-port, RAMB18 = 0.5)\n";
  for (const auto& it : items) {
    char line[160];
    std::snprintf(line, sizeof line, "  %-28s %6ld x %-5d %6.1f RAMB36  (%s)\n", it.name.c_str(), it.depth, it.width,
                  it.bram36, it.shape.c_str());
    os << line;
    total += it.bram36;
  }
  os << "  total                        " << total << " RAMB36\n  fits (block RAM only):";
  for (const Part& p : kParts)
    if (p.bram36 >= total) os << " " << p.name << " (" << int(std::lround(100.0 * total / p.bram36)) << "%)";
  os << "\n";
  return os.str();
}

}  // namespace qcldpc
