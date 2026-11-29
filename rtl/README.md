# RTL

SystemVerilog implementation of the QC-LDPC codec, bit-exact with the C++
model. The algorithm and architecture are in
[`docs/architecture.md`](../docs/architecture.md).

| Block | Status | Top module |
|---|---|---|
| Encoder | **implemented, verified** against `qcldpc vectors` | `enc/qcldpc_enc_top.sv` |
| Decoder | planned (see *Decoder: planned interfaces* below) | — |

```
rtl/
  common/qcldpc_dbg_cnt.sv     saturating 32-bit debug counter (compiles to 0 when disabled)
  common/qcldpc_sync_fifo.sv   valid/ready FIFO with level, high-water and full-cycle debug outputs
  enc/qcldpc_enc_core.sv       streaming encoder core
  enc/qcldpc_enc_top.sv        AXI4-Stream + APB3 wrapper, output FIFO, registers, debug counters
  lint.vlt                     Verilator waivers (generated packages only)
tb/
  enc_tb.sv, run_enc.sh        clocked encoder testbench (Verilator --binary --timing)
  run_enc_regress.sh           lint + testbench across widths, FIFO depths, DEBUG, stall patterns
```

The code-specific parts come from the model and are never hand-edited:
* `qc_code_pkg.sv`: code dimensions, parity-structure parameters, ROM word
  formats.
* `enc_columns.mem`: the (layer, shift) pairs of every info column.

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

## Decoder: planned interfaces

These follow the same conventions. They are written down here so the
decoder RTL and its testbench start from an agreed contract.

* **Input `s_axis`:** the read patterns of one page in transmitted order,
  READ_BITS (1 or 3) bits per codeword bit, packed LSB-first. The frame
  length is `N_TX · READ_BITS / DATA_W` beats, and the read mode comes from
  CTRL.
* **Output `m_axis`:** the decoded info, 16 528 B, followed by one status
  beat: converged, chain-fix used, layers processed, iterations. A decode
  that fails still delivers its data, flagged.
* **APB:**
  * CTRL / STATUS / IRQ as above;
  * `READ_MODE`;
  * the LLR LUT (8 × 5-bit entries);
  * iteration limits (hard 30, soft 50);
  * ET check threshold K;
  * chain-fix enable;
  * per-frame result registers.
* **Debug counters:**
  * at the input buffer, output buffer and Q FIFO: level, high-water and full
    cycles;
  * stream beats and stalls;
  * frames converged / failed / rescued by chain fix;
  * ET check passes;
  * iteration histogram buckets;
  * last-frame cycles.
