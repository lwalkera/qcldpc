# RTL

SystemVerilog implementation of the QC-LDPC codec, bit-exact with the C++
model. The algorithm and architecture are in
[`docs/architecture.md`](../docs/architecture.md).

| Block | Status | Top module |
|---|---|---|
| Encoder | **implemented, verified** against `qcldpc vectors` | `enc/qcldpc_enc_top.sv` |
| Decoder | **implemented, verified** bit-exact: overlapped pipeline, page buffers | `dec/qcldpc_dec_top.sv` |

```
rtl/
  common/qcldpc_dbg_cnt.sv     saturating 32-bit debug counter (compiles to 0 when disabled)
  common/qcldpc_sync_fifo.sv   valid/ready FIFO (distributed or block RAM, any depth) with level,
                               high-water and full-cycle debug outputs
  enc/qcldpc_enc_core.sv       streaming encoder core
  enc/qcldpc_enc_top.sv        AXI4-Stream + APB3 wrapper, output FIFO, registers, debug counters
  dec/qcldpc_dec_lane.sv       one check-node lane: phase-1 / phase-2 arithmetic, min tracking
  dec/qcldpc_dec_core.sv       decoder core: loader, read/write engines, ET, check passes, chain fix,
                               output pass (overlapped with the next frame's load)
  dec/qcldpc_dec_top.sv        AXI4-Stream + APB3 wrapper, page FIFOs, registers, debug counters
  lint.vlt                     Verilator waivers (generated packages only)
tb/
  enc_tb.sv, run_enc.sh        clocked encoder testbench (Verilator --binary --timing)
  run_enc_regress.sh           lint + testbench across widths, FIFO depths, DEBUG, stall patterns
  dec_tb.sv, run_dec.sh        decoder testbench: core or top, event-by-event trace comparison
  run_dec_regress.sh           lint + 5 vector sets x {core, top, top0, topsmall}, streamed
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
* **AXI4-Stream data:** ports `s_axi_st_*` (in) and `m_axi_st_*` (out), with
  `X_INTERFACE_INFO` attributes that map them to Vivado's AXI4-Stream
  interface. Signals `tdata`, `tvalid`, `tready`, `tlast`; there is no
  `tkeep` or `tstrb`, and a TUSER signal only where a block says so: the
  decoder's frame command, `s_axi_st_cmd`, named for what it carries.
  `DATA_W` is a parameter and a multiple of 8.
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
* **Input `s_axi_st`:** one frame of info is `INFO_BITS / DATA_W` beats,
  16,528 B (2,066 beats at 64 bits).
* **Output `m_axi_st`:** the codeword in transmission order. That is the info,
  passed through as it arrives, then parity blocks p0, p1 … p56. In total
  18,352 B (2,294 beats at 64 bits), with `tlast` on the last beat.
* **Next frame:** input for it is accepted once the current frame's parity
  has been emitted.

**Throughput** (measured, no stalls): 8,898 clocks per frame at 64 bits, or
44 µs per page at 200 MHz, about 7× the 400 Mbit/s requirement (8,782 at
128 bits). The λ engine takes G = 4 clocks per column entry, 16 per info
block, so it holds input back to about one beat in four (counted in
`DBG_ENGINE_STALL`). At 8 bits the bus alone needs 18,352 clocks per frame,
still about 3.6× the requirement. The first version, with a 256-bit engine,
took 2,414 clocks at 64 bits for about twice the logic.

**Inside:**
1. **Block assembler:** a 256-bit assembler. At the frame's last beat, the
   shortened tail of the last info block is zero-filled.
2. **λ engine:** banked like the decoder, `NE` = 64 lanes. Bit i of a
   256-bit block is lane i / G of word i mod G (G = 4). A two-stage
   read-modify-write XORs `rot(u_c, s)` into the λ row of each (layer, shift)
   of the column, one 64-bit word per clock.
   * λ is a 228 × 64 b simple dual-port RAM (one RAMB36).
   * Word a of `rot(u, s)` is u's word (a + s) mod G, rotated by s / G lanes
     (one more when a + s mod G wraps): a 64-lane, 6-stage rotator.
   * Per-row "written" flags replace clearing λ between frames; a row's
     later words take the flag its first word saw.
   * A running XOR of every rotated word gives Σλ, for p0.
3. **Parity FSM:** p0 = rot(Σλ, −s_mid). Then each λ row is read a word per
   clock, and p_{r+1} = λ_r ⊕ p_r ⊕ [r = X_ROW]·rot(p0, s_mid) (constant
   rotations: wiring) is streamed out `Z / DATA_W` beats per block.
4. **Output FIFO:** absorbs output backpressure.

**Resources (Yosys, see *Synthesis* below):** 3.3 k LUTs, 2.3 k flip-flops
and 3 RAMB36: the column ROM (517 × 60 b, marked `rom_style = "block"`) in 2,
λ in 1. At most 7 fabric levels between registers. The 256-bit-wide first
version needed 5.9 k LUTs, 2.8 k flip-flops and 0.4 k LUTs of LUT-RAM, with
13 levels. Most of the remaining logic feeds seven 256-bit registers
(assembler, handover block, Σλ, p0, previous and output parity, λ row).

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
| 0x100 | DBG_IN_BEATS | `s_axi_st` beats accepted |
| 0x104 | DBG_IN_STALL | cycles `s_axi_st_tvalid` and not `tready`: the source waits |
| 0x108 | DBG_ENGINE_STALL | of those, cycles the λ engine was still busy with the previous block |
| 0x10C | DBG_OUT_BEATS | `m_axi_st` beats delivered |
| 0x110 | DBG_OUT_BACKPRESSURE | cycles `m_axi_st_tvalid` and not `tready`: the sink is slow |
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
| `IN_FIFO_DEPTH` | `N_TX / DATA_W` (2,294) | input FIFO, beats: one hard-read page. `3 * N_TX / DATA_W` holds a soft page. 0: no FIFO. |
| `OUT_FIFO_DEPTH` | `INFO_BITS / DATA_W + 1` (2,067) | output FIFO, beats: one decoded page and its status beat. 0: no FIFO. |
| `DEBUG` | 1 | debug counters |
| `SCHED_FILE`, `GSTART_FILE`, `LOFF_FILE`, `CMASK_FILE` | | ROM images: schedule order, group starts, layer offsets, column-to-layer masks |

**Streams:**
* **Input `s_axi_st`:** one page of read patterns in transmitted order,
  `READ_BITS` (1 or 3, from the frame's command) bits per codeword bit, packed
  LSB-first across beats. That is `N_TX · READ_BITS / DATA_W` beats per frame:
  2,294 for a hard read or 6,882 for a soft read, at 64 bits. The layout is
  described below under *Read-pattern layout*.
* **Frame command, `s_axi_st_cmd[2:0]`:** read on a frame's first beat and
  ignored on the others. It is the `s_axi_st` interface's TUSER signal; an
  `X_INTERFACE_INFO` attribute maps it as such for Vivado IP packaging.

  | Bits | Field | Meaning |
  |---|---|---|
  | [0] | `CMD_SOFT`, read mode | 0: 1-bit hard read, 1: 3-bit soft read (sets the frame's length) |
  | [2:1] | `CMD_LUT`, hard LUT | which of the four `LUT_HARD` tables a hard read uses; ignored for a soft read |

  The command travels with the frame through the input FIFO, so commands
  queue with their pages: a controller can send a normal read, a read with
  the die's neighbour-wordline compensation and a soft re-read back to back,
  each decoded with its own table. The status beat echoes the command.
* **Output `m_axi_st`:** the decoded info, 16,528 B in byte order (2,066 beats
  at 64 bits), then one status beat with `tlast` (below). A failed decode
  still delivers its hard decisions, flagged as not converged.

**Status beat:** the last beat of every frame, and the only one with `tlast`.

| Bits | Field | Meaning |
|---|---|---|
| [15:0] | layers processed | Layers decoded (MB = 57 per iteration): iterations used = ⌈layers / 57⌉. A frame that hits the limit shows 57 × the limit, for example 1,710 at 30 iterations. |
| [16] | converged | 1: the hard decision satisfies every parity check (exact, `flags + check` early termination or a successful chain fix). 0: decode failed. The info bytes before it are the best-effort hard decisions. |
| [17] | rescued | 1: the iteration limit was hit and the parity-chain fix then produced a valid codeword (frames with [17] set also have [16] set). |
| [18] | read mode | the frame's command, echoed: 0 hard, 1 soft |
| [20:19] | hard LUT | the frame's command, echoed (sent value, also for a soft read) |
| [23:21] | — | 0 |
| [31:24] | check passes | Early-termination read-only check passes run, saturating at 255. |
| [DATA_W−1:32] | — | 0 |

The same fields, in the same positions, are kept in `LAST_RESULT` (0x050).
A frame with [16] = 0 also counts in `FRAMES_FAILED` and sets
`STATUS.DECODE_FAIL`; one with [17] = 1 counts in `FRAMES_RESCUED`. In a NAND
controller, [16] = 0 is the cue for a soft re-read.

**Read-pattern layout on `s_axi_st`:**
* **Codeword bit order:** transmitted order, the same as the encoder output
  and the NAND page: info bits 0 … 132,223 (16,528 bytes), then the parity
  block columns kb, kb+1, … (14,592 bits). The 128 shortened bits at the end
  of the last info block are not sent; the decoder loads them as +APP_MAX (a
  certain '0').
* **Packing:** each codeword bit takes `READ_BITS` consecutive stream bits,
  LSB first. Pattern bit k of codeword bit j is stream bit `READ_BITS·j + k`,
  and stream bit s is bit `s mod DATA_W` of beat `s / DATA_W` (byte 0 in
  `tdata[7:0]`). Patterns run straight across beat boundaries. At 64 bits and
  a 3-bit read, beat 0 holds the patterns of codeword bits 0–20 in
  `tdata[62:0]` and bit 0 of bit 21's pattern in `tdata[63]`. Beat 1 starts
  with that pattern's bits 1–2. Patterns realign with beats every 3 beats
  (64 codeword bits). A hard read has one bit per codeword bit: stream bit j
  is codeword bit j.
* **Pattern meaning:** the pattern is the index of the level the cell falls
  into, in plain binary (not Gray code). It indexes the LUT of the frame's
  mode:

  | 3-bit pattern | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 |
  |---|---|---|---|---|---|---|---|---|
  | level | strongest '0' | | | weakest '0' | weakest '1' | | | strongest '1' |
  | default LLR (`LUT_SOFT`) | +15 | +10 | +6 | +2 | −2 | −6 | −10 | −15 |

  The MSB (bit 2) is the hard-read bit, the value a 1-bit read gives for the
  same cell. A hard read's bit is 0 for '0' (`LUT_HARD`: +15) and 1 for '1'
  (−15) in every table by default. A device that labels its soft levels differently only needs the 8
  LUT entries permuted to match.

**Page buffers** (`docs/architecture.md` §5.3): by default each FIFO holds
one page, in block RAM. The source can send page n+1 while page n decodes,
and the sink can take page n while page n+1 decodes. The core spends one pass
per page outside decoding: it reads page n's hard decisions out of the APP
RAM while it writes page n+1's LLRs in, column by column, each info column
after it has been read. Both FIFOs are optional:
* **Depth 0:** no FIFO, and none of its block RAM (5 RAMB36 each). The core
  stalls `s_axi_st` while decoding and `m_axi_st` back-pressure stalls the pass.
  Use this behind a DMA engine that keeps pages in external memory and
  streams them at the core's pace.
* **Small depths (≤ 64):** distributed-RAM FIFOs that only smooth the
  streams.

**Inside:**
1. **Loader:** the read patterns go through a gearbox into one of two
   block-column assemblers, 64 patterns per clock, while the other is written
   to the APP RAM through the LLR LUT, one word (64 LLRs) per clock. The
   shortened bits are loaded as +APP_MAX. It runs whenever the core is not
   decoding, so a page loads in 2,296 clocks when its beats arrive at one per
   clock.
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
     read-to-write latency stays at about 11 clocks, plus any write stall, well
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
   * APP RAM: 2,296 × 576 b;
   * C2V records: 228 × 64 × 19 b, through a 36-bit port (7,752 × 36, 34
     beats per group): prefetched while the previous group is read,
     committed during the group's write-back;
   * C2V signs: 8,732 × 64 b;
   * Q buffer: 2 slots × 39 × 64 × 10 b.

   Iteration 0 treats the record and sign RAMs as zero instead of clearing
   them.
4. **Output pass:** reads the G words of each info column into one of two
   column buffers while the other is sent, one beat per clock, then the
   status beat. The next frame's loader runs alongside.
5. **Frame FSM:** load → layers, with early-termination bookkeeping and check
   passes → chain fix → output pass (with the next load) → next frame.

**Status:** bit-exact with the model. Measured (Verilator, regression
vectors):
* **Decode:** about 9,200–9,300 clocks per iteration on long decodes, against
  the ideal 8 732. The difference is a write bubble of about 6 clocks at each
  layer boundary while early termination runs, plus the check passes. Before
  pipelining for 200 MHz it was 9,030–9,120; the one-group-at-a-time first
  version took about 20 600.
* **Between decodes,** with the page FIFOs: 2,303 clocks for hard reads
  (2,296 is one APP word per clock), the output of one page and the load of
  the next in one pass. A soft page is limited by its 6,882 input beats:
  6,889 clocks. Before the page buffers, load and output took 4,593 + 4,652
  clocks for a hard read.
* **First page:** 2,304 clocks from its first beat to decode start.
* **Per page at 200 MHz:** about 6.9 iterations fit the 400 Mbit/s budget,
  enough up to RBER ≈ 0.68% (`docs/architecture.md` §5.2).
* **Pipeline:** read engine: schedule, APP / sign read, rotate (register),
  lane R_old (register), lane Q (register), min tracking with the Q and sign
  writes. Write engine: schedule, Q read, lane new-message magnitude
  (register), lane add / saturate (register), rotate (register), APP write
  port (register). Read-to-write latency L is about 11 (the schedule allows
  35).

Next: Vivado for timing.

### Register map

| Offset | Name | Access | Content |
|---|---|---|---|
| 0x000 | ID | RO | `0x51444543` ("QDEC") |
| 0x004 | VERSION | RO | `0x00030000` |
| 0x008 | CTRL | RW | [0] ENABLE: accept frames (reset 1). [1] SOFT_RESET. [2] DBG_CLEAR. [5] ET_EN (reset 1). [6] CHAIN_FIX_EN (reset 1). |
| 0x00C | STATUS | RO / W1C | [0] BUSY (a frame is loading, decoding or being output), [2:1] PHASE (0 idle, 1 load only, 2 decode, 3 output with the next load). Sticky, W1C: [8] ERR_TLAST_EARLY, [9] ERR_TLAST_MISSING, [10] DECODE_FAIL (a frame did not converge), [11] FRAME_DONE. |
| 0x010 | FRAMES | RO | frames decoded |
| 0x014 | CFG0 | RO | [15:0] Z, [31:16] DATA_W |
| 0x018 | CFG1 | RO | [15:0] KB, [31:16] MB |
| 0x01C | CFG2 | RO | [7:0] NH, [11:8] CH_W, [15:12] APP_W, [19:16] C2V_W |
| 0x020 | CAPS | RO | [0] DEBUG present |
| 0x024 | IRQ_EN | RW | [11:8]: enables for STATUS[11:8] |
| 0x028 | FIFO_DEPTHS | RO | [15:0] input FIFO, [31:16] output FIFO |
| 0x030 | ITER_LIMIT | RW | [7:0] hard read (reset 30), [15:8] soft read (reset 50) |
| 0x034 | ET_K | RW | [6:0] check pass when at most this many layers are unverified (reset 4) |
| 0x040 | LUT_HARD01 | RW | hard tables 0 and 1, a byte per entry: [7:0] table 0 entry 0, [15:8] table 0 entry 1, [23:16] and [31:24] table 1. Signed, low CH_W bits used. Reset +15, −15 for every table. |
| 0x044 | LUT_SOFT_LO | RW | entries 0–3, a byte each (reset 15, 10, 6, 2) |
| 0x048 | LUT_SOFT_HI | RW | entries 4–7 (reset −2, −6, −10, −15) |
| 0x04C | LUT_HARD23 | RW | hard tables 2 and 3, as LUT_HARD01 |
| 0x050 | LAST_RESULT | RO | last frame: [15:0] layers, [16] converged, [17] rescued, [18] read mode, [20:19] hard LUT, [31:24] check passes |
| 0x054 | FRAMES_FAILED | RO | frames not converged |
| 0x058 | FRAMES_RESCUED | RO | frames rescued by the chain fix |

The frame command (`s_axi_st_cmd`) is sampled when a frame's first beat is accepted on
`s_axi_st` and travels with the frame. The registers are used when the frame
reaches the core: `ITER_LIMIT` when its first beat leaves the input FIFO,
`LUT_*` while it loads, `ET_*` and `CHAIN_FIX_EN` while it decodes. With
frames queued in the FIFO, change them only between bursts (STATUS.BUSY = 0
and the source idle).

### Debug counters (`DEBUG = 1`)

| Offset | Name | Counts |
|---|---|---|
| 0x100 | DBG_IN_BEATS | `s_axi_st` beats accepted |
| 0x104 | DBG_IN_STALL | cycles `s_axi_st_tvalid` and not `tready` |
| 0x108 | DBG_IN_FIFO_LEVEL | input FIFO occupancy now |
| 0x10C | DBG_IN_FIFO_MAX | input FIFO high-water mark |
| 0x110 | DBG_IN_FIFO_FULL | cycles the input FIFO was full |
| 0x114 | DBG_OUT_BEATS | `m_axi_st` beats delivered, status beats included |
| 0x118 | DBG_OUT_BACKPRESSURE | cycles `m_axi_st_tvalid` and not `tready` |
| 0x11C | DBG_OUT_FIFO_LEVEL | output FIFO occupancy now |
| 0x120 | DBG_OUT_FIFO_MAX | output FIFO high-water mark |
| 0x124 | DBG_OUT_FIFO_FULL | cycles the output FIFO was full |
| 0x128 | DBG_LOAD_CYCLES | cycles loading with no output pass running (the first page, or a late source) |
| 0x12C | DBG_DECODE_CYCLES | cycles decoding, chain fix included |
| 0x130 | DBG_OUTPUT_CYCLES | cycles in the output pass (the next page's load overlaps it) |
| 0x134 | DBG_LAST_FRAME_CYCLES | last frame: decode start to status beat |
| 0x138 | DBG_LAYERS | layers processed |
| 0x13C | DBG_CHECK_PASSES | early-termination read-only check passes |
| 0x140 | DBG_FRAMES_CONVERGED | frames converged |
| 0x144–0x150 | DBG_ITER_HIST0–3 | frames by iterations used: ≤ 2, 3–5, 6–10, > 10 |
| 0x154 | DBG_FRAME_PERIOD | clocks between the last two status beats (the page period when streaming) |
| 0x158 | DBG_FRAMES_STARTED | frames whose first beat reached the core |

### Verification

```
./build/qcldpc vectors --points 0,0.003 --out vdec        # any vector set
tb/run_dec.sh vdec [core|top|top0|topsmall] [-- +first=N +count=N +repeat=N
                   +in_gap=PCT +out_stall=PCT +serial=1]
tb/run_dec_regress.sh build/qcldpc work_dir                # lint + 5 sets x 4 configurations
```

`dec_tb` streams the frames' `read.mem` in back to back, as a source would,
while earlier frames decode and drain (`+serial=1` sends a frame only after
the previous one is out). For each frame it checks these, in order and event
by event, against the model's dumps:
* every APP write;
* every C2V record commit;
* every layer's early-termination flag;
* every check pass;
* every chain-fix flip;
* the decoded bytes and the status beat.

Every frame carries its command on `s_axi_st_cmd`. Even and odd frames select
different hard tables, and both hold the set's LUT. The other two tables
hold it negated, so a wrong selection breaks the trace comparison. Each
status beat must echo its frame's command. In the top modes it also
configures the core over APB (LUTs, limits, ET, chain fix) and checks the result registers, STATUS, IRQ and the
debug counters against exact expected sums. `top` uses the default page
FIFOs, `top0` none (as behind a DMA engine), `topsmall` 64-beat FIFOs.

The regression lints four configurations (default, `DEBUG = 0`, no FIFOs,
64-beat FIFOs). It then runs each set four ways: through the core with random
source gaps and sink stalls; through `top` and `top0`, every frame twice and
back to back; and through `topsmall` one frame at a time. The sets:
* hard reads that converge;
* a hard read that fails, where the chain fix gives up;
* 3-bit soft reads at the comfortable point and at the waterfall edge;
* planted parity chains, which the chain fix rescues with matching flips;
* a column-kb bit held wrong by two planted chains that end on its rows
  (`--plant-kb-chain 6`): the chain fix succeeds only through a kb
  candidate, so this set covers the working-set toggles (13 flips per frame,
  the first in column kb).

All 20 runs pass (about 15 minutes).

Not covered: a stream mixing hard and soft frames (each vector set has one
read mode), and early termination switched off.

## Synthesis (resource estimate)

```
syn/run_yosys.sh dec work_dir [path/to/sv2v]    # about 6 minutes, 1.4 GB
syn/run_yosys.sh enc work_dir [path/to/sv2v]
```

The script converts the RTL with [sv2v](https://github.com/zachjs/sv2v)
(v0.0.12 tested), maps it with Yosys (0.33 tested) `synth_xilinx -family
xc7`, and prints LUTs, LUT-RAM, flip-flops and block RAM per module. It gives
no timing. Results at the defaults (Nh = 64, 5/9/7, page FIFOs):

| Module | Logic LUTs | LUT-RAM (LUTs) | FFs | RAMB36 |
|---|---|---|---|---|
| `qcldpc_dec_lane` (× 64) | 141 | – | 69 | – |
| `qcldpc_dec_core` without the lanes | 21,307 | 16 | 12,064 | 78.5 |
| `qcldpc_dec_top` with FIFOs and counters | ≈ 1,110 | – | ≈ 1,030 | 10 |
| **decoder** | **≈ 31,400** | **16** | **≈ 17,500** | **88.5** |
| encoder (`qcldpc_enc_top`) | 3,292 | 44 | 2,298 | 3 |

* **Block RAM:** APP 40, C2V signs 18, Q buffer 9, C2V records 8, schedule
  ROM and chain-fix flip list 3.5, page FIFOs 10.
* **Largest logic in the core:** the two lane rotators (about 6.9 k LUTs) and
  the C2V records in flight (4 × 1,216 flip-flops: prefetch, current, two
  write slots).
* **Before the narrow record port** the full-width record RAM went to 6.5 k
  LUTs of LUT-RAM (80.5 RAMB36 then).
* **Coding style matters here.** Wide arrays are written with constant
  indices (a loop over the possible index values with an enable), two-way
  selects as explicit `?:`, the rotators as fixed-distance stages, shifts in
  whole units and counters at their real width. Written with variable
  indices or generic shifts, the same logic synthesised to about 190 k LUTs
  in Yosys.

### Logic levels

`syn/logic_levels.py` reads a flattened Yosys netlist (`synth_xilinx
-flatten`, `write_json`) and counts, for every register and block-RAM input
bit, the fabric levels (LUT, MUXF7, MUXF8) on the deepest path into it.
Carry chains are fast compared with fabric hops, so they don't count as
levels; endpoints whose deepest path goes through a CARRY4 chain are counted
in their own group. Decoder at the defaults, 57,292 endpoint bits:

| Fabric levels | 0 | 1 | 2–4 | 5–7 | 8–10 | 11–15 | 16–17 | 18–20 |
|---|---|---|---|---|---|---|---|---|
| endpoints, no carry chain | 27,748 | 3,543 | 6,051 | 6,956 | 67 | 814 | 328 | 10 |
| endpoints, with a carry chain | 901 | 1,973 | 2,923 | 2,350 | 2,679 | 943 | – | 6 |
| cumulative | 50% | 60% | 75% | 91.5% | 96% | 99.4% | 99.97% | 100% |

* **Datapath: at most 7 levels.** APP write register and APP / record
  addresses 7; rotated APP word into the lanes, lane outputs and rotated
  write data 6; inside a lane at most 5.
* **Early termination at a layer end: 3–6.** Everything except the layer's
  own write parity is stable while the layer is written, so the decoder
  keeps the results ready in registers (every other layer verified, a flip
  cleared another layer's flag, the arming outcome for either parity). At the
  layer end only the parity test and a few muxes remain. This costs 71
  flip-flops, saves about 180 LUTs and no clocks; it was 16–18 levels in one
  clock before. An extra clock per layer end would have cost 57 clocks per
  iteration.
* **Check-pass states: at most 7.** Choosing the next layer to check takes
  two clocks (register the candidate layers, then take the lowest), and the
  check's parity result carries a registered nonzero flag. That cost no
  flip-flops and about 25 clocks per check pass (a typical frame has 1–2).
  Precomputing the next layer during the current check was also tried: 122
  more flip-flops, still 11–12 levels for the first layer of a pass.
* **Chain fix: up to 14.** It runs only after a failed decode, so its steps
  take extra clocks freely: the scan, check-pass layer search and toggles use
  lowest-set-bit and one-hot logic; candidate generation reads a row in one
  clock and adds it in the next; a toggle forms the row, finds it and applies
  it in three; flip generation loads each pair's bounds once; the APP
  read-modify-write takes a clock more. The split cost 48 flip-flops (it was
  20 levels before).
* **Other control: up to 11** (write-engine group start, `ok_cnt`'s
  popcount, the input FIFO's counter).
* **Before pipelining** the APP write data had 16 levels and the chain fix
  37 (44 counting each CARRY4).

