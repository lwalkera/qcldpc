# qcldpc — QC-LDPC model for a NAND-page codec

C++ reference model for a quasi-cyclic LDPC encoder/decoder targeting one
large codeword per NAND page (16 KiB user data + 144 B metadata, all ECC-protected, filling an 18,352 B page),
written as the bit-exact golden model for a future, logic-lean SystemVerilog
implementation.

**Architecture document:** [`docs/architecture.md`](docs/architecture.md)
covers the encoder and decoder block diagrams, memories, datapath, schedule,
early termination and post-processing. It also has resources, correctability
and error-floor charts, the bit-exact RTL contract, assumptions and
trade-offs.

```
cmake -S . -B build && cmake --build build -j && ./build/qcldpc_tests
./build/qcldpc info                                   # default code + HW estimate
./build/qcldpc sim  --points 0.006,0.007,0.008        # hard-read (BSC) sweep
./build/qcldpc sim  --channel awgn --read-bits 3 --points 3.8,4.0          # 3-bit soft read
./build/qcldpc sim  --channel awgn --read-bits 3 --llr-lut 7,5,3,1,-1,-3,-5,-7   # fixed LUT
./build/qcldpc build --out codes/x.qc --export codes/rtl_x   # code + RTL ROM images
./build/qcldpc sched                                  # pipeline-hazard model for --nh
./build/qcldpc vectors --out vectors                  # SV testbench vectors (hard read)
./build/qcldpc vectors --out vectors_soft --channel awgn   # 3-bit soft-read vectors
```

Windows x64 build (cross-compiled with MinGW-w64, static, no DLLs):

```
cmake -S . -B build-win -DCMAKE_TOOLCHAIN_FILE=cmake/mingw-w64-x86_64.cmake [-DQCLDPC_MARCH=x86-64-v3]
cmake --build build-win -j      # build-win/qcldpc.exe, build-win/qcldpc_tests.exe
```

`scripts/run_floor.bat` runs the self-test and the error-floor campaign on
Windows. For long runs, `sim --log-failures FILE` appends a CSV row per failed
frame (reproducible from sim_seed, frame and point), and `--progress SEC`
prints a status line.

Parameters: `--info-bytes`, `--cw-bytes` / `--parity-bytes` / `--rate`, `--z`
(circulant size), `--dv` (info column weight), `--seed`; decoder `--nh`
(parallel lanes), `--ch-bits/--app-bits/--c2v-bits`, `--norm N/S` or
`--offset N`, `--iters`, `--read-bits 1|3`, `--llr-lut a,b,...`. Run `qcldpc --help` for the full list.

## Default code

| | |
|---|---|
| info | 132,224 b (16,528 B = 16,384 data + 144 metadata) |
| parity | 14,592 b (1,824 B) |
| codeword | 146,816 b (18,352 B = the whole page), rate 0.9006 |
| z / base matrix | 256 / 57 × 574 (kb = 517, mb = 57), last info block shortened by 128 b |
| column weights | 4 (info), 3 (one parity column), 2 (dual-diagonal) |
| row degree | 38–39, 2,183 circulants, 558,848 edges |
| girth | 8 (no 4- or 6-cycles; checked by BFS on the lifted graph) |
| info column shifts | all distinct within a column (`distinct_shifts`; see *Error floor*) |

Parity must be a whole number of z-bit blocks. With 128 B of metadata, the
1,840 B left over by an 18,352 B page is 57.5 blocks at z = 256. Instead, parity
is 57 blocks (1,824 B) and the other 16 B become extra metadata (144 B in all),
so the codeword fills the page and every byte is correctable. z = 128 would fit
128 B of metadata exactly (115 × 1,147) and performed the same in short runs.
z = 256 was kept because it has half the layers and circulants and fewer
pipeline drains: 20.0 k vs 22.6 k cycles per iteration (at Nh = 32) without layer overlap.
The previous 18,560 B page code is in git history.

If `info_bits` isn't a multiple of z, the tail of the last info block is
shortened (fixed to 0, not stored, and loaded as +max LLR in the decoder).

## Architecture being modelled

* **Input: hard or 3-bit soft read through an LLR LUT.** Each codeword bit
  arrives as a read pattern of `read_bits` bits (1 = hard read, 3 = 3-bit
  soft read; 1–4 supported), and the decoder maps it to a channel LLR with a
  run-time configurable table `llr_lut[2^read_bits]` of signed `ch_bits`
  values (CSRs in the RTL). Pattern 0 is the most confident '0' and
  2^k−1 the most confident '1', so the MSB is the hard-read bit. A device
  that delivers hard bit + soft bits in another order only needs the LUT
  permuted to match. Entries may be asymmetric (NAND 0→1 and 1→0 error rates
  differ) or 0 (erasure). `sim` and `replay` use the decoder's default LUT,
  fixed as a real controller's would be: ±15 for a hard read, and the tuned
  15,10,6,2 for a 3-bit read (see *Soft read*). `--llr-lut` sets another,
  and `--matched-lut` recomputes the channel-matched LUT at each point.
  Patterns are plain-binary level indices, not Gray code. On the decoder's
  input stream they are packed LSB first in transmitted bit order: pattern
  bit k of codeword bit j is stream bit `read_bits·j + k`, the same layout as
  `read.mem` in the test vectors. `rtl/README.md` (*Read-pattern layout*) has
  the details and a worked example.

Most of the logic saving comes from the partial-parallel memory organisation
of Zhang et al. (arXiv 2110.07906, §III-A), applied to a plain QC-LDPC layered
decoder:

* **Nh lanes, G = z/Nh groups.** Each block row (layer) is processed as G
  row-groups. Group *g* holds rows $`g + tG`$ (lane $`t = 0, \dots, N_h-1`$). These rows
  never share a column, so groups run conflict-free and in any order. Results
  are **bit-identical for every Nh** (the tests check this), so Nh is a pure
  area/throughput knob.
* **APP memory:** Nh banks × (nb·G) words. Bit j of block column c is
  stored in bank $`\lfloor j/G \rfloor`$, address $`cG + (j \bmod G)`$. For
  circulant (c, s), group g:
  $`u = (g + s) \bmod z, \qquad \mathit{rot} = \lfloor u/G \rfloor, \qquad \mathit{addr} = cG + (u \bmod G)`$.
  Every lane reads the **same address**, and lane t takes bank
  $`(\mathit{rot} + t) \bmod N_h`$. So the circulant
  shifter is only **Nh** wide, not z wide. With z and Nh powers of two, this is
  just bit slicing.
* **Check-node unit:** edge-serial (one edge per clock per lane) running
  min1/min2/idx/sign. Phase 1 reads `dc` edges, phase 2 writes `dc` edges.
  Consecutive groups, and consecutive layers, overlap those two phases. The
  per-Nh schedule makes that overlap hazard-free (see *Pipeline schedule*).
* **LLR widths (ch / APP / C2V), default 5/9/7:** 5-bit channel LLRs
  (LUT entries ±15), 9-bit APP and Q, 7-bit C2V messages (6-bit magnitudes).
  4/8/6 also works and saves block RAM; see *LLR widths* below.
* **C2V storage:** compressed per row (min1, min2, idx, sign-product: 19 b at
  5/9/7, 17 b at 4/8/6)
  plus one sign bit per edge.
* **Min-sum variant:** normalised 3/4 (`(3·m) >> 2`, rounding down), with stored values taken
  after normalisation. Offset-1 lost about 0.0005 RBER on hard reads.
* **Early termination (`flags+check`, exact):** one *verified* flag per layer,
  so 57 bits. A layer is verified when the parity of the APP signs it writes is
  even for every row. A sign flip in block column c clears the flags of the
  other layers containing c. All flags set means the hard decision satisfies
  every check. When at most 4 layers are unverified and a layer flipped
  nothing, a read-only parity check of those layers runs after the next layer
  (see *Early termination* below). Cost: one write-parity XOR per lane, the 57
  flags, a column-to-layers ROM and a little read-sequencer control. There is
  no syndrome memory.

What Hasani et al. ([EURASIP JWCN 2021](https://doi.org/10.1186/s13638-021-02056-5))
were after (fewer CN units, single-weight columns per processing step, no
full-matrix wiring) comes from this organisation without their
register-rotation of the whole APP vector, which would not scale to a
146,816-bit codeword.

**Bit-exact contract for the RTL:** the channel LLR is `llr_lut[pattern]`
with no further scaling. Saturation is symmetric, $`\pm(2^{b-1}-1)`$, magnitudes
clip to c2v width before the min compare (strict `<`, so the first minimum
wins), and LLR > 0 means bit 0. Layer order is the code's layer order. Edge
order and group order within a layer don't change any output: min1/min2 don't
depend on order, and a tied minimum means min1 == min2. They do change the stored
min1 index, so to match internal state the RTL uses the same schedule as the
model (`sched_nh<N>.mem` and `group_start_nh<N>.mem`; `--sched opt` in `sim`).
Every APP read must see the latest write in layer order. The schedule
guarantees this without hazard logic for pipeline latency up to
`MAX_HAZARD_FREE_LATENCY`. Early termination follows `flags+check` exactly:
flag updates after each layer, check passes armed and run as described in
*Early termination*. It sets the number of layers processed.

**Encoder:** the parity part is dual-diagonal (IRA, as in 802.11n/5G-NR). The
encoder is the info-part syndrome per block row (banked like the decoder's
APP memory, with its own 64-lane rotator), followed by an XOR accumulator; see `include/qcldpc/encoder.hpp`.

## First results (earlier code, fixed 4/8/6-bit, Nh-independent)

Hard read (BSC), 20 max iterations, normalised 3/4: 0/200 frame errors at RBER
0.007 (avg 8.7 it), 2/200 at 0.0075 and about 50% at 0.008. 3-bit soft read
(AWGN proxy, step 0.5σ): 0/100 at raw BER 1.48% (4.2 dB). At 1.67% (4.0 dB) it
was 22/79 with the channel-matched LUT and 13/100 with the fixed linear LUT
`7,5,3,1,-1,-3,-5,-7`.
These are short runs of a few hundred frames, not error-floor data.

For the earlier 18,560 B page code (rate 0.89, 2,048 B parity): 0/120 at 0.008
and 1/120 at 0.0085. There, offset-1 min-sum gave 1/200 at 0.008 and 20/83 at
0.0085, which is why normalised 3/4 is the default.

## LLR widths: 5/9/7 default, 4/8/6 to save block RAM

`--ch-bits`, `--app-bits` and `--c2v-bits` set the widths. The default is
5/9/7 because at the waterfall edge (hard read, RBER 0.0075, max 30
iterations) it had about 7× lower FER than 4/8/6 and needed about 15% fewer
iterations: FER 1.3e-3 and 9.4 iterations, against 9.0e-3 and 11.1 (see
*Error floor*). **4/8/6 is a valid way to save block RAM:** 83 instead of 87.5
RAMB36 at Nh = 64 with a hard read, and narrower lanes and rotators, about 12%
less lane logic. It costs more on soft reads: at 1.67% raw BER the 3-bit soft read had
no errors in 300,000 frames at 5/9/7, but FER 1.8e-2 at 4/8/6. Use 4/8/6
only when hard reads matter most. At RBER 0.0065 and below, both had no frame errors in the
runs so far: 1 M frames per point for 4/8/6, 200 k for 5/9/7. The narrow
widths only give up margin at the waterfall edge, and a few percent of
iterations there. The model, vectors and RTL tables are parameterised by the
widths, so switching only needs regenerated vectors (`qcldpc vectors
--ch-bits 4 --app-bits 8 --c2v-bits 6`). With a 4-bit channel the default LUT
is ±7 (hard read) or 7,5,3,1,−1,−3,−5,−7 (3-bit read).

## Soft read: threshold spacing, LUT and iteration limit

A 3-bit soft read sorts each cell into 8 levels using 7 read thresholds; the
decoder maps each level to an LLR through the LUT. In the AWGN model the
thresholds are spaced `--step` σ apart around the hard threshold. Both choices
matter a lot, and they interact. All results below are 5/9/7, current code,
with every configuration decoding the same frames.

* **Screening** (300 frames per point): with the LUT fixed at 15,11,6,2,
  spacing thresholds 0.4σ apart gave no failures at 1.83% raw BER, against
  0.3% at 0.5σ. 0.3σ and 0.6σ failed about 25% and 0.75σ almost every
  frame.
* **The weakest LUT level must be 2.** 15,11,6,1 failed 37% where 15,11,6,2
  failed 0.3%. A weakest level of 3, or scaling the whole table down
  (12,8,4,1 or 10,7,4,1), is far worse too.
* **The channel-matched LUT is not the best:** normalised min-sum doesn't use
  LLRs the way exact belief propagation would, so the LUT is tuned by
  simulation.

**Windows campaign, max 30 iterations,** up to 300,000 frames per point:

| raw BER | 0.5σ, 15,11,6,2 (previous) | **0.4σ, 15,10,6,2 (default)** | 0.4σ, 15,9,5,2 | 0.35σ, 15,8,5,2 |
|---|---|---|---|---|
| 1.94% | 0.85 | 0.52 | 0.54 | 0.49 |
| 1.88% | 0.25 | 0.069 | 0.073 | 0.059 |
| 1.83% | 1.1e-2 | **9.4e-4** | 8.8e-4 | 8.9e-4 |
| 1.77% | 2e-5 (6 / 300,000) | **0 / 300,000** | 0 / 300,000 | 0 / 300,000 |
| 1.72% | 0 / 300,000 | 0 / 300,000 | 0 / 300,000 | 0 / 300,000 |
| avg iterations at 1.77% | 9.5 | 8.6 | 8.6 | 8.6 |

* **The three tuned configurations are equivalent,** within the ±7% sampling
  noise of about 200 errors each.
* **Against the previous setting** they have about 12× fewer failures at
  1.83% raw BER, and need about 10% fewer iterations.
* **No floor:** no frame converged to a wrong codeword. The small-residual
  failures were all still converging at the limit.

**Iteration limit for soft reads.** Re-decoding all 201 failures at 1.83% with
the default settings:

| max iterations | 30 | 40 | **50 (soft default)** |
|---|---|---|---|
| failures left | 201 | 113 | 86 |
| FER at 1.83% | 9.4e-4 | 5.3e-4 | 4.0e-4 |

**Defaults:**
* threshold spacing 0.4σ (`--step`);
* 3-bit LUT 15,10,6,2: the tuned shape 15:10:6:2 scaled to the channel
  width, 7,5,3,1 at 4/8/6;
* iteration limit 50 for soft reads (`--iters-soft`) and 30 for hard reads
  (`--iters`). In the RTL the limit should be a run-time register set per
  read.

The AWGN model only stands in for real cell-voltage distributions, so on a
device the threshold spacing and the LUT have to be calibrated together.
Treat these values as a starting point and as a measure of how sensitive
the decoder is to them.

## Throughput target: 400 Mbit/s (USB 2)

400 Mbit/s of user data is 50 MB/s, or one 16 KiB page every 327.7 µs. One
iteration takes $`2{,}183\,G`$ cycles if layers fully overlap, which the optimised
schedule achieves (see below). If the pipeline drains after every layer, it
takes $`2{,}183\,G + 2{,}183 + 57 \cdot 7`$ cycles (pipeline latency 8, 1-cycle write-to-read).
The table gives the largest **average** iterations per page that still sustain
400 Mbit/s (overlapped / drained):

| fclk | Nh = 32 | Nh = 64 | Nh = 128 |
|---|---|---|---|
| 150 MHz | 2.8 / 2.5 | 5.6 / 4.3 | 11.3 / 7.1 |
| 200 MHz | 3.8 / 3.3 | **7.5 / 5.8** | 15.0 / 9.4 |
| 250 MHz | 4.7 / 4.1 | 9.4 / 7.2 | 18.8 / 11.8 |

Measured average cost per page in iterations, hard read, max 20,
`flags+check` early termination. This includes its read-only check passes and
pipeline drains (`cost_it` in `sim`):

| raw BER | 0.0005 | 0.001 | 0.002 | 0.003 | 0.004 | 0.005 | 0.006 | 0.0065 | 0.007 |
|---|---|---|---|---|---|---|---|---|---|
| cost (it) | 1.74 | 1.95 | 2.47 | 2.96 | 3.54 | 4.34 | 5.63 | 6.49 | 7.88 |

**Default is Nh = 64.** At 200 MHz with the optimised schedule (full overlap),
it sustains 400 Mbit/s up to about RBER 0.0069. Without overlap, it does so up
to about 0.006. With the earlier full-sweep early termination, those limits
were 0.0065 and 0.0055.
Block RAM is about the same as at Nh = 32 (see *FPGA target*). The cost is
lanes and two 64 × 9 b, 6-stage rotators. Pages that hit
max iterations, or need a soft re-read, need an input queue to absorb them,
because a page that runs the full 30 iterations (the default limit) takes about 4× the per-page budget.

## FPGA target: AMD 7-series (Artix-7 / Kintex-7)

`qcldpc info` maps every decoder memory onto RAMB36E1/RAMB18E1 as simple
dual-port RAM, picking the cheapest aspect ratio including 512 × 72, and lists
the parts it fits (`include/qcldpc/fpga.hpp`). The mapping uses two facts about
the architecture:
* **APP:** all Nh lanes read and write the same address. The "Nh banks" are
  one 2,296 × 512 b RAM followed by the rotator, not 64 separate RAMs.
* **C2V records:** they are read and written once per group, at least 38
  cycles apart. They go through a narrow port over 34 beats per group (31
  at 4/8/6): 8 RAMB36 instead of 17 at full width.

Nh = 64, hard read / 3-bit soft read, default 5/9/7 widths (4/8/6 in
parentheses):

| memory | shape | RAMB36 |
|---|---|---|
| APP 2,296 × 576 (2,296 × 512 at 4/8/6) | 5 × 8 of 512×72 | 40 (37.5) |
| C2V signs 8,732 × 64 | 9 × 2 of 1024×36 | 18 |
| Q FIFO + read hard decision 78 × 640 (78 × 576) | 9 (8) of 512×72 | 9 (8) |
| C2V records (time-multiplexed) | 8 of 4096×9, 34 beats (7 of 1024×36, 31 beats) | 8 (7) |
| input FIFO, one page of read patterns: 2,294 × 68 (6,882 × 68 for a soft page) | 5 (14) of 512×72 | 5 / 14 |
| output FIFO, one decoded page + status: 2,067 × 65 | 5 of 512×72 | 5 |
| schedule ROM 2,183 × 19 | | 2.5 |
| **total, 5/9/7 (4/8/6)** | | **87.5 / 96.5 (83 / 92)** |

The page FIFOs are the RTL's input and output buffers (`rtl/README.md`). The
second figure in each pair sizes the input FIFO for a whole 3-bit soft page;
the RTL default holds one hard-read page, which serves both modes (a soft page
just overlaps less of its load with decoding). Both FIFOs are just over 2,048
deep, so each tiles as 5 RAMB36 here; Vivado may pack them into 4.5.
At 5/9/7, Nh = 32 needs 78.5 / 87.5 and Nh = 128 needs 104.5 / 113.5. At
4/8/6 the figures are 77 / 86 and 97 / 106.

**Logic (Yosys synthesis of the RTL, `syn/run_yosys.sh`):** the decoder
(Nh = 64, 5/9/7) maps to about 31 k LUTs, 17.5 k flip-flops and 88.5 RAMB36,
with no DSPs; the 64 lanes are 9 k of those LUTs. The encoder is
3.3 k LUTs, 2.3 k flip-flops and 3 RAMB36. Yosys/ABC counts usually exceed Vivado's,
so these are upper estimates; `rtl/README.md` has the breakdown. The earlier
hand estimate (about 11 k LUTs) left out the record slots, the loader and
output pass, and the chain-fix and early-termination control.

| part | RAMB36 | LUTs | decoder (Nh = 64) uses: block RAM, hard / soft-page input FIFO (4/8/6) | LUTs |
|---|---|---|---|---|
| XC7A75T | 105 | 47 k | 83% / 92% (79% / 88%) | ≈ 67%: tight with the NAND and USB logic and the encoder |
| **XC7A100T** | 135 | 63 k | 65% / 71% (61% / 68%) | ≈ 50% |
| XC7K70T | 135 | 41 k | 65% / 71% (61% / 68%) | ≈ 77% |
| XC7A200T, XC7K160T and up | ≥ 325 | ≥ 101 k | ≤ 30% | ≤ 31% |

**Clock and lanes.** Block RAM isn't the limit. The datapath is short:
subtract, saturate, 5-bit min compare, 4:1-mux rotator stages. 200 MHz is a
realistic target on Kintex-7 (all grades) and Artix-7 -2/-3. On Artix-7 -1,
plan for about 150–180 MHz. That is an engineering estimate until the RTL
goes through Vivado (Yosys gives no timing). Iteration budget per page at 400 Mbit/s (8,732 cycles/iteration at
Nh = 64), and the RBER where the measured cost reaches it:

| clock | Nh = 64 budget | 400 Mbit/s up to RBER | Nh = 128 budget |
|---|---|---|---|
| 150 MHz | 5.6 | ≈ 0.006 | 11.3 (≈ 0.0075) |
| 180 MHz | 6.8 | ≈ 0.0066 | 13.5 |
| 200 MHz | 7.5 | ≈ 0.0069 | 15.0 |

These budgets assume the ideal 8,732 clocks per iteration and no time outside
decoding. The RTL measures about 9,200 per iteration and spends 2,303 clocks
per page on the combined output/load pass, so its budget at 200 MHz is about
6.9 iterations. With the 5/9/7 costs (*Error floor*) that is 400 Mbit/s up to
RBER ≈ 0.68%, against ≈ 0.71% for the ideal pipeline (≈ 0.65% at 180 MHz,
≈ 0.59% at 150 MHz).

Recommendation: **Nh = 64 at 200 MHz on an XC7A100T (-2) or larger.** An
XC7K70T holds the decoder (77% of its LUTs) but leaves little for the rest.
The datapath is pipelined to at most 7 fabric levels between registers;
the chain-fix control reaches 14 (`rtl/README.md`, *Logic levels*).
On an Artix-7 -1, Nh = 64 still gives 400 Mbit/s to about RBER 0.006. Nh = 128
costs 17 more RAMB36 and about 6 k LUTs, and restores the margin.

## Error floor

Plain Monte-Carlo reaches FER around 1e-5 to 1e-6 per point, at about
40 frames/s here or far more on a modern machine (see `scripts/run_floor.bat`).
Below that, the floor comes from small trapping sets, which two tools search
for directly (`include/qcldpc/floor.hpp`):

* `qcldpc tsearch` grows error clusters shaped like trapping sets. It starts
  from each block column (offset 0 suffices by QC symmetry), then repeatedly
  adds the bit that minimises the number b of unsatisfied checks. Each (a, b)
  pattern is decoded as the only errors.
* `qcldpc chains` importance-samples the trapping set the search found:
  runs of consecutive **dual-diagonal parity bits**. It plants a length-k
  chain plus BSC background noise at p, then estimates
  ```math
  \mathrm{FER} \approx \sum_k (\mathit{mb} - k)\, z\, p^k (1-p)^2\, P(\text{fail} \mid k)
  ```

**Finding: dual-diagonal parity chains are absorbing sets.** Parity columns
kb+1 … kb+mb−1 have weight 2 and shift 0. k consecutive wrong ones at one offset
leave only the two end checks unsatisfied: a (k, 2) trapping set. The interior
checks are satisfied, so they reinforce the wrong values. Each end bit sees
one check saying flip and one saying keep, and the channel also says keep.
Min-sum cannot leave that state. Measured with 200 planted frames per k and
the plain decoder:

| k | P(fail \| k), p = 0.004 | P(fail \| k), p = 0.006 |
|---|---|---|
| 2–3 | 0 | 0 |
| 4 | ≈ 1% | ≈ 2% |
| ≥ 5 | 100% | 100% |

That gives a floor of FER ≈ 5e-8 at RBER 0.004 and ≈ 4.5e-7 at 0.006, mostly
from k = 4 and 5. It is detected (early termination not met), so it costs a
re-read rather than corrupting data, but it sits right where the waterfall
ends.

**Fix: parity-chain post-processing (`chain_fix`, default on).** It runs only
after a failed decode:
1. One read-only syndrome sweep finds the unsatisfied rows; give up beyond 16.
2. Try no flip, then each bit of the weight-3 parity column kb implied by an
   unsatisfied row. Toggle that bit's rows; every offset must then hold an
   even number of unsatisfied rows.
3. Pair the rows at each offset in row order and flip the chain bits between
   each pair (APP v → −v, 0 → −1).
4. Accept only if a verification sweep finds a zero syndrome, so the fix is
   exact. Info bits are never touched.

It costs two or three sweeps of reads, only on failed frames, so throughput
is unaffected. In the RTL it is a small post-processing FSM over the existing
read path, plus an unsatisfied-row FIFO of 16 entries. With it, `chains`
rescued every planted chain of length 4–8 at p = 0.006 (0 failures in 200
frames per k). The tests check that every stuck chain on dv = 3 and dv = 4 test
codes is rescued exactly. Vectors record the flips (`post.mem`).

`tsearch` with the fix (574 block columns × 2 trials, clusters of 3–12 bits,
each decoded on its own): no cluster of up to 6 bits fails. Failures start at
a = 7: 1 failure at a = 7, 3 at a = 8. These are an info bit plus
parity-chain pieces, which the fix deliberately leaves alone. Their
contribution is about $`p^7`$ × (count), roughly 1e-12 at RBER 0.007.

**Deep Monte-Carlo (Windows campaign, 1,000,000 frames at RBER 0.007, max 20
iterations, no chain fix):** 21 frames had data errors (FER 2.1e-5) and none
were undetected. Another 8 had correct data but never satisfied every check.
`qcldpc replay` of all 29 frames (they regenerate bit-identically from the
log):

* The 8 data-correct failures were slow convergence that ended with a lone
  dual-diagonal parity bit. **The chain fix rescues all 8.**
* None of the 21 is a trapping set. About 14 were still converging at the
  limit, with codeword errors falling steadily (e.g. 548, 441, 218, 69, 8),
  and 7 had stalled at 600–850 errors.
* With a higher iteration limit (same frames, chain fix on), the 21 shrink:

| max iterations | frames with data errors | FER at RBER 0.007 |
|---|---|---|
| 20 (previous default) | 21 | 2.1e-5 |
| **30 (default)** | 4 | 4e-6 |
| 40 | 3 | 3e-6 |
| 60 | 2 | 2e-6 |

At this point the iteration limit, not a floor, sets the FER. The extra
iterations only cost time on the rare failing page, so **the default limit is
now 30**. Results elsewhere in this README marked "max 20" were measured
before the change. Average iterations are unaffected, because only frames
still failing at 20 use the extra ten.

**Second Windows campaign (max 30 iterations, chain fix on):**

| hard read 4/8/6 | RBER 0.0065 | 0.006 | 0.0055 |
|---|---|---|---|
| frames | 1,000,000 | 1,000,000 | 1,000,000 |
| failures of any kind | 0 | 0 | 0 |
| avg iterations | 6.39 | 5.46 | 4.79 |

That makes FER < 3e-6 (95%) from RBER 0.0065 down.

Quantisation at the waterfall edge, RBER 0.0075 (4/8/6 measured here; the
others in the campaign):

| widths ch/APP/C2V | FER | avg iterations | RAMB36 (Nh = 64, hard read) |
|---|---|---|---|
| 4/8/6 (default then) | 9.0e-3 | 11.1 | 83 |
| 5/9/7 | 1.3e-3 | 9.4 | 87.5 |
| float, α = 0.8 | 4.0e-3 | 10.8 | — |

At RBER 0.007 and 0.0065, 5/9/7 had 0 failures in 200 k frames each, and float
had 1 failure at 0.007.

3-bit soft read (fixed linear LUT): FER 1.8e-2 at raw BER 1.67% (4.0 dB), and 0
in 200 k frames at 1.57%, 1.48% and 1.38%.

Parity chains, 20,000 frames per k: without the fix, P(fail | 3) = 5e-5,
P(fail | 4) = 1.6–2.6%, and P(fail | k ≥ 5) = 1. The floor would be
1.1e-7 / 3.1e-7 / 7.1e-7 at RBER 0.004 / 0.005 / 0.006. With the fix, 3
failures remained in 360 k planted frames, an estimate ≤ 5e-12.

`tsearch` with 8 trials per column again found nothing below a = 7: 7 failures
at a = 7 and 11 at a = 8. Almost all were the same structure: **info column
455, which has shift 42 in both layers 8 and 13.** Its bit at offset j touches
rows $`(8,\ j-42)`$ and $`(13,\ j-42)`$, the ends of a 5-bit parity chain, so bit plus
chain is a (6, 2) trapping set. 11 info columns repeat a shift; 455 has the
shortest chain. Importance sampling of 455 at RBER 0.006 (k of its 6 bits
wrong plus noise): 0/1,500 failures for k ≤ 4, 3/1,500 for k = 5, 86/1,500 for
k = 6, so about 2e-11 in all. It's negligible, but the construction can
forbid repeated shifts within a column at no cost.

**Construction change:** the default code is now built with
`distinct_shifts`, so no info column repeats a shift. Its girth is still 8 and
its rate and degrees are unchanged. On it, `tsearch` (1 trial per column,
clusters of up to 10 bits) finds no failing cluster below a = 8. The smallest
failures left are column-kb parity structures of 8 or more bits, around
$`p^8 \approx 10^{-18}`$ per pattern. Unless noted, the measurements in this section were
made on the previous code (commit c078fa0, at the widths stated), which is
statistically equivalent; the code file is in git history.

**Confirmation campaign on the current code (Windows, max 30 iterations,
chain fix):**
* **Hard read, 5/9/7 (default):** 0 failures in 10⁶ frames at RBER 0.60% and
  0.65%, 1 in 10⁶ at 0.70%, and FER 1.2e-3 at 0.75% (9.41 iterations). That
  matches the previous code.
* **Hard read, 4/8/6:** 1 in 300,000 at 0.70%, and 9.0e-3 at 0.75%.
* **Only failure at 0.70%:** frame 237932, the same frame at both widths. It
  is a waterfall frame with 1,162 raw errors, about 4σ high, stalled near
  800 codeword errors.
* **3-bit soft read, 5/9/7, LUT 15,11,6,2, 0.5σ thresholds (since retuned,
  see *Soft read*):** 0 in 300,000 at 1.48%, 1.57% and
  1.67% raw BER. A short local run found 0 in 1,500 at 1.77% and FER 0.21 at
  1.88%. At 4/8/6 the same soft read failed 1.8% of frames at 1.67%, so the
  wider widths matter far more for soft reads.
* **`tsearch`, 8 trials per column:** nothing fails below a = 8 (3 at a = 8,
  17 at a = 9).

**Low-weight codewords:** an exhaustive check (517 × 517 × 256 combinations)
finds no codeword made of one or two info bits plus parity-chain segments,
on both the previous and the current code. So
every codeword has at least three info bits, and the dual-diagonal structure
adds no low-weight codewords of its own.

## Early termination

All rules are exact: a stop means the hard decision is a codeword. They follow
the same decoding trajectory and differ only in when they notice convergence.
`--et` selects the rule. Average cost per page in iterations (200 frames per
point, hard read; `flags+check` includes its check passes and drains):

| raw BER | 0.0005 | 0.002 | 0.004 | 0.006 | 0.007 |
|---|---|---|---|---|---|
| `sweep`: 57 consecutive clean layers (previous default) | 2.38 | 3.23 | 4.34 | 6.47 | 8.74 |
| `flags`: per-layer verified flags | 1.87 | 2.66 | 3.76 | 5.87 | 8.10 |
| **`flags+check`, K = 4 (default)** | **1.74** | **2.47** | **3.54** | **5.63** | **7.88** |
| `syndrome`: oracle, full syndrome tracked on every flip | 1.38 | 2.23 | 3.34 | 5.47 | 7.74 |

`sweep` always spends exactly one iteration more than the oracle, confirming
convergence. `flags` recovers about half of that. Only the layers whose
columns changed lose their verification, so most of the wait is for those few
layers to come round again. `flags+check` checks them directly. A check is
armed after a layer that flipped no APP sign, once at most K layers are
unverified. It runs after the next layer, which an overlapped pipeline has
already started. The decoder drains the pipeline (about dc + L cycles) and
reads only the unverified layers, computing row parity of the current hard
decisions. Then it resumes at the layer after that. A layer that fails its
check isn't checked again until it is processed or invalidated. K = 4 gave the
lowest cost; larger K spends more on failing checks than it saves. What
remains, 0.1–0.35 iterations above the oracle, would need a full syndrome
memory (14.6 k bits with 4 update ports), and a bit-flipping first pass
couldn't beat the oracle's 1.4 iterations at low RBER. Neither is worth the
logic.

For the RTL this is part of the bit-exact behaviour: it sets how many layers
are processed. Vectors record each layer's verified flag (`layer.mem`) and
every check pass (`et_check.mem`).

## Pipeline schedule

`qcldpc sched [--nh N] [--latency L] [--w2r W] [--qbufs Q] [--export DIR]` runs
a cycle-exact model of the APP pipeline (`include/qcldpc/schedule.hpp`). It
models one read port and one write port, each moving one edge per clock for
all Nh lanes, in order. A group's writes start `L` cycles after its last read.
A read sees a write issued at least `W` cycles earlier. Each group reuses the
Q buffer of the group `Q` before it. Decoding timing doesn't depend on the
data, so stalls are static. An independent checker (`check_trace`) replays the
timed reads and writes. It confirms every read sees the write that sequential
layered decoding implies. Default code, L = 8, W = 1, Q = 2:

| Nh | ideal | layers drained | natural order, overlapped (stale reads without stall logic) | optimised |
|---|---|---|---|---|
| 32 | 17,464 | 20,046 | 17,540 | 17,464 |
| 64 | 8,732 | 11,314 | 8,856 (15/iteration) | **8,732** |
| 128 | 4,366 | 6,948 | 4,588 | 4,366 |
| 256 | 2,183 | 4,765 | 2,695 | 2,184 |

The optimiser is deterministic and takes under a second for Nh ≤ 128:
1. **Edge order:** each layer writes columns the next layer reads first, and
   reads columns the previous layer wrote last.
2. **Group start:** a greedy pick per layer.
3. **Local search:** swaps edges in any layer that still stalls.

For Nh = 64 step 1 alone reaches zero stalls. The schedule stays hazard-free
for any pipeline latency up to 35 cycles, so **the RTL needs no hazard
detection or stall logic**. It just follows the schedule ROM and asserts its
latency is at most `MAX_HAZARD_FREE_LATENCY`. With the natural order, an
overlapped pipeline would read stale APP data 15 times per iteration.

`build --export DIR` (or `sched --export DIR`) writes, for the chosen Nh:
* `sched_nh<N>.mem`: edges in schedule order, same word format as
  `schedule.mem`.
* `group_start_nh<N>.mem`: one entry per layer.
* `qc_sched_nh<N>_pkg.sv`: NH, G, the pipeline assumptions, cycles per
  iteration and `MAX_HAZARD_FREE_LATENCY`.
* `stall_nh<N>.mem`: a stall table, written only if some stall remains.


## Test vectors

`qcldpc vectors --out DIR` writes a self-contained, deterministic set for the
SystemVerilog testbench. It includes the code tables, the Nh = 64 optimised
schedule ROMs, the LUT, and one directory per frame. Default frames: BSC at
RBER 0 (noiseless), 0.003, 0.006 and 0.0085 (fails after 30 iterations). With
`--channel awgn` the frames are 3-bit soft reads at 0, 4.4, 4.2 and 4.0 dB. Use
`--points` and `--frames-per-point` for other sets, and `--trace-iters N` to
limit the memory-traffic dump. `--plant-chain K` adds a run of K wrong
staircase parity bits to every frame (the chain fix's target), and
`--plant-kb-chain K` a column-kb bit held wrong by two K-bit runs ending on
its rows (the chain fix's kb-candidate path). Generation takes about a second. The default
set is about 47 MB, mostly the failing frame, so `vectors/` is git-ignored.

Each frame contains:
* `read.mem`: the read patterns the decoder consumes.
* `info.mem` / `parity.mem`: also usable as encoder vectors.
* `app_wr.mem`: every APP write in issue order, as {bank address, Nh bank
  values}.
* `c2v_wr.mem`: every group's new compressed C2V records.
* `layer.mem`: each layer's early-termination clean flag.
* `hard.mem`: the decoded bytes.
* `expect.svh`: converged, layers, line counts and error counts.

The RTL is in-order and its timing doesn't depend on the data, so a testbench
can compare the APP write port and the C2V write port line by line. The first
mismatch then points to the exact layer, group and edge. Bit layouts are in
`FORMAT.txt` and widths in `vectors_pkg.sv`. Bytes are LSB-first: bit p is
bit p % 8 of byte p / 8.

`tb/run_vectors.sh DIR` builds `tb/vec_replay_tb.sv` with Verilator (5.020
tested) against a set's generated packages. It replays every vector in a real
simulator, exiting non-zero on any mismatch, in about 10 s for the default set.
The testbench checks that `$readmemh` reads the format as documented, and is the
starting point for the decoder testbench: there `app_wr.mem` becomes the
reference for the RTL's APP write port.

The C++ test suite does the same replay using only those files. It rebuilds the
APP image from `read.mem` + `lut.mem`, and checks every write address against
the exported `sched_nh<N>.mem` / `group_start_nh<N>.mem`. It applies the
writes and checks the result against `hard.mem`, and re-encodes `info.mem`
against `parity.mem`.

## Layout

```
include/qcldpc/  code.hpp encoder.hpp decoder.hpp channel.hpp schedule.hpp floor.hpp vectors.hpp
                 fpga.hpp
src/             code.cpp (construction, cycles, I/O, RTL export) encoder.cpp decoder.cpp channel.cpp
                 schedule.cpp (pipeline model, schedule optimiser, schedule ROM export)
                 floor.cpp (trapping-set search, parity-chain importance sampling)
                 vectors.cpp (testbench vector dump) fpga.cpp (7-series block-RAM map) main.cpp
tests/           test_qcldpc.cpp
docs/            architecture.md, figures/ (make_figures.py regenerates the SVG charts)
rtl/             SystemVerilog encoder and decoder (AXI4-Stream + APB3, debug counters,
                 verified bit-exact against the model); see rtl/README.md
tb/              vec_replay_tb.sv, run_vectors.sh (Verilator replay of a vector set);
                 enc_tb.sv / dec_tb.sv and their run / regression scripts
syn/             run_yosys.sh: 7-series resource estimate (sv2v + Yosys);
                 logic_levels.py: histogram of fabric levels between registers
codes/           saved code + exported RTL tables (qc_code_pkg.sv, schedule.mem, layer_degree.mem,
                 sched_nh64.mem, group_start_nh64.mem, qc_sched_nh64_pkg.sv)
```

## Next steps

1. Error floor: fold in the Windows campaign (deep FER, 5/9/7-bit and float
   comparison, soft read, larger `chains` / `tsearch` runs). Classify its
   failure logs with `qcldpc replay`.
2. RTL: the encoder and the decoder are done and bit-exact (`rtl/README.md`):
   overlapped read/write pipeline, page buffers with the next page's load
   overlapping the previous page's output, C2V records in block RAM through
   a narrow port. Yosys synthesis gives the resource counts
   (`syn/run_yosys.sh`, `syn/logic_levels.py`); the datapath is pipelined
   to at most 7 fabric levels, early termination too, and the chain fix to
   14. Next: Vivado for timing.

## License

GNU General Public License v3.0; see [`LICENSE`](LICENSE).
