# RTL

SystemVerilog implementation of the QC-LDPC codec, bit-exact with the C++
model. The algorithm and architecture are in
[`docs/architecture.md`](../docs/architecture.md).

| Block | Status | Top module |
|---|---|---|
| Encoder | **implemented, verified** against `qcldpc vectors` | `enc/qcldpc_enc_top.sv` |
| Decoder | **implemented, verified** bit-exact; first version without read/write overlap (see below) | `dec/qcldpc_dec_top.sv` |

```
rtl/
  common/qcldpc_dbg_cnt.sv     saturating 32-bit debug counter (compiles to 0 when disabled)
  common/qcldpc_sync_fifo.sv   valid/ready FIFO with level, high-water and full-cycle debug outputs
  enc/qcldpc_enc_core.sv       streaming encoder core
  enc/qcldpc_enc_top.sv        AXI4-Stream + APB3 wrapper, output FIFO, registers, debug counters
  dec/qcldpc_dec_lane.sv       one check-node lane: phase-1 / phase-2 arithmetic, min tracking
  dec/qcldpc_dec_core.sv       decoder core: load, pass engine, ET, check passes, chain fix, output
  dec/qcldpc_dec_top.sv        AXI4-Stream + APB3 wrapper, input/output FIFOs, registers, debug counters
  lint.vlt                     Verilator waivers (generated packages only)
tb/
  enc_tb.sv, run_enc.sh        clocked encoder testbench (Verilator --binary --timing)
  run_enc_regress.sh           lint + testbench across widths, FIFO depths, DEBUG, stall patterns
  dec_tb.sv, run_dec.sh        decoder testbench: core or top, event-by-event trace comparison
  run_dec_regress.sh           lint + 4 vector sets x {core, top}
```

The code-specific parts come from the model and are never hand-edited:
* `qc_code_pkg.sv`: code dimensions, parity-structure parameters, ROM word
  formats.
* `enc_columns.mem`: the (layer, shift) pairs of every info column (encoder).
* `layer_offset.mem`: each layer's first entry in the schedule ROM
  (decoder).
* `col_layer_mask.mem`: per column, the mask of layers containing it
  (decoder early termination).
* `sched_nh<N>.mem`, `group_start_nh<N>.mem`: the decoder schedule for N
  lanes.

`qcldpc build --export DIR` writes them for a code, and every `qcldpc vectors`
set includes them. The default code's copies are in `codes/rtl_z256/`.

## Conventions (all blocks)

* **Clock and reset:** one clock, `aclk`, for streams and APB. `aresetn` is
  synchronous and active low.
* **AXI4-Stream data:** `tdata`, `tvalid`, `tready`, `tlast`; there is no
  `tkeep`, `tstrb` or `tuser`. `DATA_W` is a parameter and a multiple of 8.
  Bytes are little-endian, byte 0 in `tdata[7:0]`. Bits are LSB-first: bit i
  of beat b is stream bit `b·DATA_W + i`. This is the same order as the
  `.mem` vector files, where bit p is bit p mod 8 of byte p/8.
* **Framing by beat count:** a frame is a fixed number of beats. `tlast` is
  checked but never used to re-frame. A mismatch sets a sticky STATUS error
  (W1C), so a misbehaving source cannot desynchronise the core. Output
  streams assert `tlast` on each frame's last beat.
* **APB3 registers:** a 12-bit address and 32-bit data, `PREADY` always 1,
  `PSLVERR` always 0. Unmapped addresses read 0 and ignore writes. The common
  register layout:

  | Offset | Name | Access | Content |
  |---|---|---|---|
  | 0x000 | ID | RO | block magic |
  | 0x004 | VERSION | RO | 0xMMMMmmmm |
  | 0x008 | CTRL | RW | [0] ENABLE (reset 1), [1] SOFT_RESET (self-clearing), [2] DBG_CLEAR (self-clearing) |
  | 0x00C | STATUS | RO / W1C | [0] BUSY, block-specific state bits; error bits from [8] up, sticky, write 1 to clear |
  | 0x024 | IRQ_EN | RW | enables per STATUS error bit, same bit positions; `irq` = OR of enabled set errors |
  | 0x100… | DBG_* | RO | debug counters |

* **Debug counters:** with `DEBUG = 1` there are counters around every FIFO
  and stream interface. Each is a saturating 32-bit counter, cleared by
  `CTRL.DBG_CLEAR` or reset. `CAPS[0]` says whether they're present. With
  `DEBUG = 0` they read 0 and cost no logic.

## Encoder: `qcldpc_enc_top`

| Parameter | Default | |
|---|---|---|
| `DATA_W` | 64 | stream width. Must divide Z = 256 and INFO_BITS. 8, 16, 32, 64 and 128 are tested. |
| `FIFO_DEPTH` | 32 | output FIFO, beats (power of two) |
| `DEBUG` | 1 | debug counters |
| `ROM_FILE` | `"enc_columns.mem"` | column ROM image |

**Streams:**
* **Input `s_axis`:** one frame of info is `INFO_BITS / DATA_W` beats,
  16 528 B (2 066 beats at 64 bits).
* **Output `m_axis`:** the codeword in transmission order. That is the info,
  passed through as it arrives, then parity blocks p0, p1 … p56. In total
  18 352 B (2 294 beats at 64 bits), with `tlast` on the last beat.
* **Next frame:** input for it is accepted once the current frame's parity
  has been emitted.

**Throughput** (measured, no stalls): 2 414 clocks per frame at 64 bits, or
12 µs per page at 200 MHz, about 27× the 400 Mbit/s requirement. At 128 bits
it is 2 298 clocks: the λ engine does 4 RMW per 256-bit block, so it holds
input back (counted in `DBG_ENGINE_STALL`). At 8 bits the bus alone
needs 18 352 clocks per frame, still about 3.6× the requirement (estimate;
the 8-bit runs had random gaps).

**Inside:**
1. **Block assembler:** a 256-bit assembler. At the frame's last beat, the
   shortened tail of the last info block is zero-filled.
2. **λ engine:** a two-stage read-modify-write that XORs `rot(u_c, s)` into
   the λ row of each (layer, shift) of the column, one entry per clock.
   * λ is a 57 × 256 b simple dual-port RAM.
   * A same-cycle read of the row being written is forwarded.
   * Per-row "written" flags replace clearing λ between frames.
   * A running XOR of every rotated block gives Σλ, for p0.
3. **Parity FSM:** p0 = rot(Σλ, −s_mid). Then
   p_{r+1} = λ_r ⊕ p_r ⊕ [r = X_ROW]·rot(p0, s_mid), streamed out
   `Z / DATA_W` beats per block.
4. **Output FIFO:** absorbs output backpressure.

**Estimated resources:** about 1 k LUTs for the 256-bit barrel rotator. The
λ RAM takes 4 RAMB36 at 512 × 72, or LUT-RAM. The column ROM, 517 × 60 b,
takes about 2 RAMB36. The output FIFO uses LUT-RAM. These aren't synthesised
yet.

### Register map

| Offset | Name | Access | Content |
|---|---|---|---|
| 0x000 | ID | RO | `0x51454E43` ("QENC") |
| 0x004 | VERSION | RO | `0x00010000` |
| 0x008 | CTRL | RW | [0] ENABLE: accept input (reset 1). [1] SOFT_RESET: clears core and FIFO; registers and counters are kept. [2] DBG_CLEAR. |
| 0x00C | STATUS | RO / W1C | [0] BUSY, [1] PARITY_PHASE, [8] ERR_TLAST_EARLY: `tlast` before a frame's last beat. [9] ERR_TLAST_MISSING: no `tlast` on a frame's last beat. |
| 0x010 | FRAMES | RO | codewords emitted (wraps) |
| 0x014 | CFG0 | RO | [15:0] Z, [31:16] DATA_W |
| 0x018 | CFG1 | RO | [15:0] KB, [31:16] MB |
| 0x01C | CFG2 | RO | INFO_BITS |
| 0x020 | CAPS | RO | [0] DEBUG present, [31:16] FIFO_DEPTH |
| 0x024 | IRQ_EN | RW | [8] ERR_TLAST_EARLY, [9] ERR_TLAST_MISSING |

### Debug counters (`DEBUG = 1`)

| Offset | Name | Counts |
|---|---|---|
| 0x100 | DBG_IN_BEATS | `s_axis` beats accepted |
| 0x104 | DBG_IN_STALL | cycles `s_axis_tvalid` and not `tready`: the source waits |
| 0x108 | DBG_ENGINE_STALL | of those, cycles the λ engine was still busy with the previous block |
| 0x10C | DBG_OUT_BEATS | `m_axis` beats delivered |
| 0x110 | DBG_OUT_BACKPRESSURE | cycles `m_axis_tvalid` and not `tready`: the sink is slow |
| 0x114 | DBG_FIFO_LEVEL | output FIFO occupancy now |
| 0x118 | DBG_FIFO_MAX | output FIFO high-water mark |
| 0x11C | DBG_FIFO_FULL | cycles the output FIFO was full |
| 0x120 | DBG_LAST_FRAME_CYCLES | clocks from the last frame's first info beat to its last parity beat entering the FIFO |

### Verification

```
./build/qcldpc vectors --points 0 --frames-per-point 4 --out vec_enc   # 4 random frames
tb/run_enc.sh vec_enc [DATA_W] [DEBUG] [FIFO_DEPTH] [-- +seed=N +in_gap=PCT +out_stall=PCT]
tb/run_enc_regress.sh vec_enc     # lint (4 configs) + 8 testbench runs
```

`enc_tb` streams every frame of the set back to back, with random input gaps
and output backpressure, and runs these checks:
* **Data:** every output beat is compared with `info.mem` + `parity.mem`,
  which come from the C++ encoder. `tlast` must be on exactly each frame's
  last beat.
* **Error path:** an extra frame carries `tlast` on the wrong beat. That must
  set both tlast errors and `irq`, and W1C must clear them.
* **Registers:** ID and CFG. With `CTRL.ENABLE = 0` the core must accept
  nothing.
* **Counters:** the exact beat counts, the FIFO high-water mark and the
  frame-cycle count, and `DBG_CLEAR`.

All runs pass at `DATA_W` 8–128, FIFO depth 4–32, `DEBUG` on and off, and
0–80% gaps and stalls.

## Decoder: `qcldpc_dec_top`

Bit-exact with `FixedDecoder`. The core implements:
* the schedule order;
* layered normalised min-sum at 5/9/7;
* `flags + check` early termination with read-only check passes;
* parity-chain post-processing;
* the input LUT;
* separate hard and soft iteration limits.

| Parameter | Default | |
|---|---|---|
| `NH` | 64 | lanes (G = Z / NH groups per layer) |
| `DATA_W` | 64 | stream width, 32 or 64 |
| `CH_W` / `APP_W` / `C2V_W` | 5 / 9 / 7 | LLR widths (4 / 8 / 6 to save block RAM) |
| `IN_FIFO_DEPTH`, `OUT_FIFO_DEPTH` | 64, 64 | stream FIFOs, beats |
| `DEBUG` | 1 | debug counters |
| `SCHED_FILE`, `GSTART_FILE`, `LOFF_FILE`, `CMASK_FILE` | | ROM images: schedule order, group starts, layer offsets, column-to-layer masks |

**Streams:**
* **Input `s_axis`:** one page of read patterns in transmitted order,
  `READ_BITS` (1 or 3, from `CTRL.READ_MODE`) bits per codeword bit, packed
  LSB-first across beats. That is `N_TX · READ_BITS / DATA_W` beats per frame:
  2 294 for a hard read or 6 882 for a soft read, at 64 bits.
* **Output `m_axis`:** the decoded info, 16 528 B in byte order (2 066 beats
  at 64 bits), then one status beat with `tlast`. The status beat holds
  [15:0] layers processed, [16] converged, [17] rescued by the chain fix and
  [31:24] check passes. A failed decode still delivers its hard decisions,
  flagged as not converged.

**Inside:**
1. **Page load:** the read patterns go through a gearbox and the LLR LUT, 64
   LLRs per clock, are assembled per block column, and are written to the APP
   RAM. The shortened bits are loaded as +APP_MAX.
2. **Overlapped pipeline** (`docs/architecture.md` §4.4): two engines run
   at once, each streaming one edge per clock through the 64 lanes
   (`qcldpc_dec_lane`), linked by two group slots (Q values and new C2V
   record).
   * **Read engine:** phase-1 reads (Q, min tracking, new signs) of group
     after group, across layer boundaries. It also runs read-only row-parity
     jobs for check passes and chain-fix sweeps.
   * **Write engine:** commits a group's C2V record and writes back its APP
     values (phase 2), collecting the write parity and the flipped columns for
     early termination.
   * **Lockstep:** a slot is released 5 edges before its write group ends, so
     the next read group starts in step with the write engine. Each group's
     read-to-write latency stays at about 7 clocks, plus any write stall, well
     inside the schedule's hazard-free limit (35).
   * **Layer boundaries:** the write engine starts a layer only after early
     termination has processed the previous one. On convergence, read-ahead is
     discarded; it has committed nothing. A check pass reads while the next
     layer's reads are in flight; it sees the right APP state, because that
     layer's writes wait for it.
   * **Hazard monitor:** in simulation only, a pending bit per APP word
     (set by a phase-1 read, cleared by its write-back). Any read of a pending
     word stops the run with `$fatal`.
3. **Memories:**
   * APP RAM: 2 296 × 576 b;
   * C2V records: 228 × 64 × 19 b;
   * C2V signs: 8 732 × 64 b;
   * Q buffer: 2 slots × 39 × 64 × 10 b.

   Iteration 0 treats the record and sign RAMs as zero instead of clearing
   them.
4. **Frame FSM:** load → layers, with early-termination bookkeeping and check
   passes → chain fix → output.

**Status:** bit-exact with the model. Measured (Verilator, regression
vectors):
* **Decode:** about 9 030–9 120 clocks per iteration on long decodes, against
  the ideal 8 732. The difference is a 3-clock write bubble at each layer
  boundary while early termination runs, plus the check passes. The previous
  one-group-at-a-time version took about 20 600.
* **Load:** 4 593 clocks for a hard read, 9 179 for a soft read.
* **Output:** about 4 650 clocks without back-pressure. The testbench applies
  random back-pressure, so its reports are higher.

Next:
1. Page load and output overlapped with decoding, using an input page buffer.
2. Synthesis on the target part.

### Register map

| Offset | Name | Access | Content |
|---|---|---|---|
| 0x000 | ID | RO | `0x51444543` ("QDEC") |
| 0x004 | VERSION | RO | `0x00010000` |
| 0x008 | CTRL | RW | [0] ENABLE: accept frames (reset 1). [1] SOFT_RESET. [2] DBG_CLEAR. [4] READ_MODE: 0 hard 1-bit, 1 soft 3-bit (reset 0). [5] ET_EN (reset 1). [6] CHAIN_FIX_EN (reset 1). |
| 0x00C | STATUS | RO / W1C | [0] BUSY, [2:1] PHASE (0 idle, 1 load, 2 decode, 3 output). Sticky, W1C: [8] ERR_TLAST_EARLY, [9] ERR_TLAST_MISSING, [10] DECODE_FAIL (a frame did not converge), [11] FRAME_DONE. |
| 0x010 | FRAMES | RO | frames decoded |
| 0x014 | CFG0 | RO | [15:0] Z, [31:16] DATA_W |
| 0x018 | CFG1 | RO | [15:0] KB, [31:16] MB |
| 0x01C | CFG2 | RO | [7:0] NH, [11:8] CH_W, [15:12] APP_W, [19:16] C2V_W |
| 0x020 | CAPS | RO | [0] DEBUG present |
| 0x024 | IRQ_EN | RW | [11:8]: enables for STATUS[11:8] |
| 0x028 | FIFO_DEPTHS | RO | [15:0] input FIFO, [31:16] output FIFO |
| 0x030 | ITER_LIMIT | RW | [7:0] hard read (reset 30), [15:8] soft read (reset 50) |
| 0x034 | ET_K | RW | [6:0] check pass when at most this many layers are unverified (reset 4) |
| 0x040 | LUT_HARD | RW | [7:0] entry 0, [15:8] entry 1. Signed, low CH_W bits used. Reset +15, −15. |
| 0x044 | LUT_SOFT_LO | RW | entries 0–3, a byte each (reset 15, 10, 6, 2) |
| 0x048 | LUT_SOFT_HI | RW | entries 4–7 (reset −2, −6, −10, −15) |
| 0x050 | LAST_RESULT | RO | last frame: [15:0] layers, [16] converged, [17] rescued, [31:24] check passes |
| 0x054 | FRAMES_FAILED | RO | frames not converged |
| 0x058 | FRAMES_RESCUED | RO | frames rescued by the chain fix |

The configuration is sampled when a frame's first beat is accepted.

### Debug counters (`DEBUG = 1`)

| Offset | Name | Counts |
|---|---|---|
| 0x100 | DBG_IN_BEATS | `s_axis` beats accepted |
| 0x104 | DBG_IN_STALL | cycles `s_axis_tvalid` and not `tready` |
| 0x108 | DBG_IN_FIFO_LEVEL | input FIFO occupancy now |
| 0x10C | DBG_IN_FIFO_MAX | input FIFO high-water mark |
| 0x110 | DBG_IN_FIFO_FULL | cycles the input FIFO was full |
| 0x114 | DBG_OUT_BEATS | `m_axis` beats delivered, status beats included |
| 0x118 | DBG_OUT_BACKPRESSURE | cycles `m_axis_tvalid` and not `tready` |
| 0x11C | DBG_OUT_FIFO_LEVEL | output FIFO occupancy now |
| 0x120 | DBG_OUT_FIFO_MAX | output FIFO high-water mark |
| 0x124 | DBG_OUT_FIFO_FULL | cycles the output FIFO was full |
| 0x128 | DBG_LOAD_CYCLES | cycles in page load |
| 0x12C | DBG_DECODE_CYCLES | cycles decoding, chain fix included |
| 0x130 | DBG_OUTPUT_CYCLES | cycles in output |
| 0x134 | DBG_LAST_FRAME_CYCLES | first input beat to status beat, last frame |
| 0x138 | DBG_LAYERS | layers processed |
| 0x13C | DBG_CHECK_PASSES | early-termination read-only check passes |
| 0x140 | DBG_FRAMES_CONVERGED | frames converged |
| 0x144–0x150 | DBG_ITER_HIST0–3 | frames by iterations used: ≤ 2, 3–5, 6–10, > 10 |

### Verification

```
./build/qcldpc vectors --points 0,0.003 --out vdec        # any vector set
tb/run_dec.sh vdec [core|top] [-- +first=N +count=N +out_stall=PCT]
tb/run_dec_regress.sh build/qcldpc work_dir                # lint + 4 sets x {core, top}
```

`dec_tb` streams each frame's `read.mem` in and checks these, in order and
event by event, against the model's dumps:
* every APP write;
* every C2V record commit;
* every layer's early-termination flag;
* every check pass;
* every chain-fix flip;
* the decoded bytes and the status beat.

In `top` mode it also configures the core over APB (read mode, LUT, limits,
ET, chain fix) and checks the result registers, STATUS, IRQ and the debug
counters against exact expected sums.

The regression covers four sets:
* hard reads that converge;
* a hard read that fails, where the chain fix gives up;
* 3-bit soft reads at the comfortable point and at the waterfall edge;
* planted parity chains, which the chain fix rescues with matching flips.

All pass, against both the core and the top.
