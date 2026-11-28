// Processing schedule and cycle-exact pipeline model for the layered decoder.
//
// A Schedule fixes, for one lane count Nh (G = z / Nh groups per layer):
//   * order[l]       : the order in which layer l's circulants (edges) are read
//                      and written, as a permutation of code.layers[l];
//   * group_start[l] : layer l processes its groups as g = (group_start + k) mod G
//                      for k = 0..G-1.
// The layer order itself is the code's layer order.
//
// Neither choice changes the decoder output: min1/min2 are order-independent,
// and when the minimum is tied min1 == min2, so every edge gets the same C2V
// value whichever index won. The stored min1 index does follow the schedule, so
// the RTL and the C++ model must use the same schedule to match internal state.
//
// Pipeline model (one APP read port and one write port, each issuing one edge
// per clock for all Nh lanes; in-order):
//   * group reads: edge e of a group is read in order; reads of consecutive
//     groups and layers are back-to-back unless a read must wait (a stall);
//   * group writes: start at max(last read of the group + latency, write port
//     free), then one edge per clock in read order (Q FIFO order);
//   * hazard: a read of an APP word (block column c, address a, all Nh banks)
//     must be issued >= w2r cycles after the last write to that word;
//   * Q buffers: group n reuses the Q buffer of group n - qbufs, so its read
//     of edge e cannot be issued before that group's write of edge e.
// Timing is data-independent, so stalls are static. The RTL can either use a
// stall-free schedule (no hazard logic at all) or replay the stall table.
#pragma once

#include <string>
#include <vector>

#include "qcldpc/code.hpp"

namespace qcldpc {

struct Schedule {
  int nh = 0;                             // 0 = not set (natural order for any Nh)
  std::vector<std::vector<int>> order;    // per layer: permutation of edge indices
  std::vector<int> group_start;           // per layer: first group, in [0, G)

  bool empty() const { return order.empty(); }
  static Schedule natural(const QcCode& code, int nh);
  // Throws std::runtime_error if the schedule does not fit the code / nh.
  void validate(const QcCode& code, int nh) const;
};

struct PipeParams {
  int nh = 64;
  int latency = 8;     // cycles from a group's last APP read issue to its first write issue
  int w2r = 1;         // a read issued >= w2r cycles after a write to the same word sees it
  int qbufs = 2;       // Q buffers (groups in flight)
  bool overlap = true; // false: each layer waits until the previous layer's writes are visible
  bool enforce = true; // false: never stall (shows which hazards a schedule has; for checking)
};

// One APP access in the simulated timeline (see simulate_pipeline's trace).
struct PipeEvent {
  long t;          // issue cycle
  long group;      // global group sequence number (program order)
  int iter, layer, slot, pos;  // iteration, layer, group slot k, schedule position e
  int word;        // APP word = col * G + address
  bool write;
};

struct PipeStats {
  long ideal_per_iter = 0;    // sum of dc * G (read port always busy)
  long cycles_per_iter = 0;   // steady state (layer 0 of one iteration to the next)
  long stalls_per_iter = 0;   // read-port idle cycles per steady-state iteration
  long stalled_reads = 0;     // reads that had to wait, per steady-state iteration
  bool periodic = true;       // steady state reached (two iterations identical)
  std::vector<long> layer_stalls;  // per layer, steady-state iteration
  // Stall cycles before each read in the steady-state iteration, indexed
  // [layer][k * dc + e] for group slot k and schedule position e.
  std::vector<std::vector<int>> stall_before;
  std::string summary() const;
};

// trace (optional) receives every APP read and write of the simulated iterations.
PipeStats simulate_pipeline(const QcCode& code, const Schedule& sched, const PipeParams& p,
                            std::vector<PipeEvent>* trace = nullptr);

// Independent check of a trace against sequential layered decoding: every read
// must see the write that program order implies (the last earlier group that
// wrote the word), given that a read at t sees writes issued at <= t - w2r; and
// no Q-buffer slot may be reused before it is written back. Returns the number
// of violating reads (0 = the timed pipeline is equivalent to the C++ model).
long check_trace(const std::vector<PipeEvent>& trace, const PipeParams& p);

// Largest pipeline latency (p.latency ignored) at which the schedule needs no
// stall logic at all (check_trace clean with enforce = false); -1 if none.
int hazard_free_latency(const QcCode& code, const Schedule& sched, const PipeParams& p);

// Hazard-aware schedule: shared-column edge ordering, greedy group starts, then
// local search on the layers that still stall. Deterministic.
Schedule optimize_schedule(const QcCode& code, const PipeParams& p, std::string* log = nullptr);

// Write the schedule ROM images for one Nh:
//   sched_nh<N>.mem        {last_in_layer, col, shift} per edge in schedule order
//                          (same word format as schedule.mem)
//   group_start_nh<N>.mem  one entry per layer
//   qc_sched_nh<N>_pkg.sv  NH, G, pipeline parameters and cycle counts
//   stall_nh<N>.mem        only if the schedule stalls: stall cycles before each
//                          read, [layer][slot][edge] order
void export_schedule(const QcCode& code, const Schedule& sched, const PipeParams& p, const PipeStats& st,
                     const std::string& dir);

}  // namespace qcldpc
