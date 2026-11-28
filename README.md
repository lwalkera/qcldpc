# qcldpc — QC-LDPC model for a NAND-page codec

C++ reference model for a quasi-cyclic LDPC encoder/decoder targeting one
large codeword per NAND page (16 KiB user data + 144 B metadata, all ECC-protected, filling an 18 352 B page),
written as the bit-exact golden model for a future, logic-lean SystemVerilog
implementation.

```
cmake -S . -B build && cmake --build build -j && ./build/qcldpc_tests
./build/qcldpc info                                   # default code + HW estimate
./build/qcldpc sim  --points 0.006,0.007,0.008        # hard-read (BSC) sweep
./build/qcldpc sim  --channel awgn --read-bits 3 --points 3.8,4.0          # 3-bit soft read
./build/qcldpc sim  --channel awgn --read-bits 3 --llr-lut 7,5,3,1,-1,-3,-5,-7   # fixed LUT
./build/qcldpc build --out codes/x.qc --export codes/rtl_x   # code + RTL ROM images
```

Parameters: `--info-bytes`, `--cw-bytes` / `--parity-bytes` / `--rate`, `--z`
(circulant size), `--dv` (info column weight), `--seed`; decoder `--nh`
(parallel lanes), `--ch-bits/--app-bits/--c2v-bits`, `--norm N/S` or
`--offset N`, `--iters`, `--read-bits 1|3`, `--llr-lut a,b,...`. Run `qcldpc --help` for the full list.

## Default code

| | |
|---|---|
| info | 132 224 b (16 528 B = 16 384 data + 144 metadata) |
| parity | 14 592 b (1 824 B) |
| codeword | 146 816 b (18 352 B = the whole page), rate 0.9006 |
| z / base matrix | 256 / 57 × 574 (kb = 517, mb = 57), last info block shortened by 128 b |
| column weights | 4 (info), 3 (one parity column), 2 (dual-diagonal) |
| row degree | 38–39, 2183 circulants, 558 848 edges |
| girth | 8 (no 4- or 6-cycles; checked by BFS on the lifted graph) |

Parity must be a whole number of z-bit blocks. With 128 B of metadata, the
1 840 B left over by an 18 352 B page is 57.5 blocks at z = 256. Instead, parity
is 57 blocks (1 824 B) and the other 16 B become extra metadata (144 B in all),
so the codeword fills the page and every byte is correctable. z = 128 would fit
128 B of metadata exactly (115 × 1147) and performed the same in short runs.
z = 256 was kept because it has half the layers and circulants and fewer
pipeline drains: 20.1 k vs 22.7 k cycles per iteration without layer overlap.
The previous 18 560 B page code is in git history.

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
  differ) or 0 (erasure). In `sim`, without `--llr-lut` the LUT is matched to
  the channel at each point. With `--llr-lut` it stays fixed, as it would in
  a real controller.

Most of the logic saving comes from the partial-parallel memory organisation
of Zhang et al. (arXiv 2110.07906, §III-A), applied to a plain QC-LDPC layered
decoder:

* **Nh lanes, G = z/Nh groups.** Each block row (layer) is processed as G
  row-groups. Group *g* holds rows `g + t·G` (lane t = 0..Nh-1). These rows
  never share a column, so groups run conflict-free and in any order. Results
  are **bit-identical for every Nh** (the tests check this), so Nh is a pure
  area/throughput knob.
* **APP memory:** Nh banks × (nb·G) words. Bit `j` of block column `c` is
  stored in bank `j / G`, address `c·G + j % G`. For circulant (c, s), group g:
  `u = (g+s) mod z`, `rot = u / G`, `addr = c·G + u % G`. Every lane reads the
  **same address**, and lane t takes bank `(rot+t) mod Nh`. So the circulant
  shifter is only **Nh** wide, not z wide. With z and Nh powers of two, this is
  just bit slicing.
* **Check-node unit:** edge-serial (one edge per clock per lane) running
  min1/min2/idx/sign. Phase 1 reads `dc` edges, phase 2 writes `dc` edges.
  Consecutive groups overlap those two phases.
* **C2V storage:** compressed per row (min1, min2, idx, sign-product: 17 b)
  plus one sign bit per edge.
* **Min-sum variant:** normalised 3/4 (`m - (m>>2)`), with stored values taken
  after normalisation. Offset-1 lost about 0.0005 RBER on hard reads.
* **Early termination:** a layer is "clean" if every row's parity of the APP
  hard decisions it reads is even and no APP sign flips on write-back. mb
  consecutive clean layers means the hard decision was constant for a full
  sweep and satisfies every check, so the stop is exact. This costs one XOR
  tree per lane plus a counter, and needs no separate syndrome pass.

What Hasani et al. (EURASIP JWCN 2021) were after (fewer CN units, single-weight
columns per processing step, no full-matrix wiring) comes from this
organisation without their register-rotation of the whole APP vector, which
would not scale to 148 k bits.

**Bit-exact contract for the RTL:** the channel LLR is `llr_lut[pattern]`
with no further scaling. The edge order inside each layer
(`schedule.mem` order) sets min1 tie-breaking (strict `<`, so the first minimum
wins). Saturation is symmetric `±(2^(b-1)-1)`, magnitudes clip to c2v width
before the min compare, and LLR > 0 means bit 0. Group order within a layer is
free (the RTL may use it to avoid pipeline hazards); layer order is not.

**Encoder:** the parity part is dual-diagonal (IRA, as in 802.11n/5G-NR). The
encoder is the info-part syndrome per block row (the same banked memory plus
Nh rotator), followed by an XOR accumulator; see `include/qcldpc/encoder.hpp`.

## First results (default code, fixed 4/8/6-bit, Nh-independent)

Hard read (BSC), 20 max iterations, normalised 3/4: 0/200 frame errors at RBER
0.007 (avg 8.7 it), 2/200 at 0.0075 and about 50% at 0.008. 3-bit soft read
(AWGN proxy, step 0.5σ): 0/100 at raw BER 1.48% (4.2 dB). At 1.67% (4.0 dB) it
was 22/79 with the channel-matched LUT and 13/100 with the fixed linear LUT
`7,5,3,1,-1,-3,-5,-7`.
These are short runs of a few hundred frames, not error-floor data.

For the earlier 18 560 B page code (rate 0.89, 2 048 B parity): 0/120 at 0.008
and 1/120 at 0.0085. There, offset-1 min-sum gave 1/200 at 0.008 and 20/83 at
0.0085, which is why normalised 3/4 is the default.

## Throughput target: 400 Mbit/s (USB 2)

400 Mbit/s of user data is 50 MB/s, or one 16 KiB page every 327.7 µs. One
iteration takes 2183·G cycles if layers fully overlap. If the pipeline drains
after every layer, it takes 2183·G + 2183 + 57·8 cycles (pipeline latency 8).
The table gives the largest **average** iterations per page that still sustain
400 Mbit/s (overlapped / drained):

| fclk | Nh = 32 | Nh = 64 | Nh = 128 |
|---|---|---|---|
| 150 MHz | 2.8 / 2.4 | 5.6 / 4.3 | 11.3 / 7.0 |
| 200 MHz | 3.8 / 3.3 | **7.5 / 5.8** | 15.0 / 9.4 |
| 250 MHz | 4.7 / 4.1 | 9.4 / 7.2 | 18.8 / 11.7 |

Measured average iterations, hard read, max 20 (these include the roughly one
extra sweep that early termination needs to confirm convergence):

| raw BER | 0.0005 | 0.001 | 0.002 | 0.003 | 0.004 | 0.005 | 0.006 | 0.007 |
|---|---|---|---|---|---|---|---|---|
| avg it | 2.4 | 2.7 | 3.2 | 3.7 | 4.4 | 5.1 | 6.5 | 8.7 |

**Default is Nh = 64.** At 200 MHz with layer overlap, it sustains 400 Mbit/s
up to about RBER 0.0065. Without overlap, it does so up to about 0.0055.
Storage is about the same as at Nh = 32: 64 APP banks of 2296 × 8 b, one BRAM36
each. The cost is lanes and two 64 × 8 b, 6-stage rotators. Pages that hit
max iterations, or need a soft re-read, need an input queue to absorb them,
because a 20-iteration page takes about 2.7× the per-page budget. Making layer
overlap hazard-free (next step 1) is worth about 30% here.


## Layout

```
include/qcldpc/  code.hpp encoder.hpp decoder.hpp channel.hpp
src/             code.cpp (construction, cycles, I/O, RTL export) encoder.cpp decoder.cpp channel.cpp main.cpp
tests/           test_qcldpc.cpp
codes/           saved code + exported RTL tables (qc_code_pkg.sv, schedule.mem, layer_degree.mem)
```

## Next steps

1. Pipeline-hazard model (about 30% of throughput at the 400 Mbit/s target): pick group/edge order per layer so layer ℓ+1 never
   reads a word that layer ℓ is still writing. Then report exact cycle counts.
2. Error-floor work: trapping-set-aware construction, longer runs or
   importance sampling, a bit-flipping first pass for low-RBER pages.
3. Test-vector dump (channel LLRs, per-layer APP snapshots, final hard
   decisions) for SV testbench comparison.
4. RTL: encoder, then decoder datapath (lane CNU, rotator, RAM banks, control
   from `schedule.mem`).
