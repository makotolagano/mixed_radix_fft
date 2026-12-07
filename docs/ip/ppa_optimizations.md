# 9. PPA optimization study

This document lists power, performance and area (PPA) optimizations for the
IP, ranked by value. Five parallel reviews (twiddle ROM, FIFOs, arithmetic,
control, architecture) produced the candidates on 2026-12-07. The strongest
candidates have prototype patches in [`ppa_patches/`](ppa_patches/README.md).

**Status:** patches 01 to 04 (section 9.2) are applied to the RTL since
2026-12-07, with one change: the exponent step `out_phase x stride` of patch
01 is an increment register (`arm_inc`) instead of a multiplier, so it cannot
use a DSP. Items X1 (radix-2² pairs) and X2 (balanced scaling) of section
9.4 are also applied, with a new model and new golden vectors. The other
items are not applied.
No Vivado run was possible, so all LUT, FF, BRAM-tile and timing numbers are
estimates unless the text says "computed". Run Vivado on XC7Z020-1 before you
use a number for a decision.

## 9.1 Summary

The four prototype patches together keep the IP bit-exact with the Python
model and pass the full regression (all 7 testbenches, including
`tb_mr_fft_top` with N up to 3240, FFT and IFFT, random gaps, cancel test).

| Metric | Baseline (`hw/` reports) | With patches 01-04 | With 01-04 and the "next" items | Source of the new number |
|---|---:|---:|---:|---|
| BRAM tiles | 34 | 25.5 (20.5 with radix-2²) | 15 (current RTL: radix-2² and power-of-two ROM split) | Calibrated model of the Vivado mapping (`scripts/bram_estimate.py`) |
| DSP48E1 | 72 | 62 | 62 (53 with radix-2², not bit-exact) | Computed (instance count) |
| Flip-flops | 12780 | about 8400 to 9700 | about 8300 to 9600 | Estimate (FIFO part computed in the GHDL netlist) |
| LUTs | 17538 | about 12400 to 14800 | about 12000 to 14600 | Estimate |
| Worst setup path | +0.043 ns at 7.6 ns | about +0.8 to +1.3 ns better | - | Estimate |
| Latency, throughput | - | unchanged | unchanged | Computed (cycle-identical in simulation) |

## 9.2 Tier 1: bit-exact, prototyped, verified

Each prototype passes the full regression alone, and the stack of all four
passes together. The patch files form a stack (apply in order 01 to 04).

### 01: Grouped twiddle ROM (`01_twiddle_grouped_rom.diff`)

- **Idea:** a slot stores one octant table only for each size M that does not
  divide another size of the slot. A config of size N reads the table of a
  multiple M at stride s = V/N, with V = lcm(M, 4). Every table then has the
  octant form, so the quarter and half levels disappear.
- **Computed:** ROM words in slots 0 to 9 fall from 16658 to 10319 (-38 %).
  Every code of every (slot, N, k) is identical to the old ROM (152530
  checks). The closest value to a rounding tie is 9.2e-5 LSB, so all cos/sin
  implementations give the same codes. An exhaustive RTL equivalence test of
  the new and old ROM (111503 pairs, slots 0 to 9) found no difference.
- **Per slot, words:** 7189 -> 4345, 4372 -> 2528, 1845 -> 1229, 616 -> 338,
  278 -> 176, 1629 -> 1162, 468 -> 323, 145 -> 111, 113 -> 87, 26 -> 20.
- **Estimated** (calibrated BRAM model): twiddle BRAM 27.5 -> 19 tiles (-8.5). Cost about +20 to 35
  LUT and +20 to 30 FF per slot (stride register and accumulator).
- **Files:** `twiddle_pkg.vhd`, `twiddle_rom.vhd`, `mr_fft_stage.vhd`.

### 02: Gauss rotator, preadder bias, DSP pre-adders (`02_gauss_rotator_preadder_bias.diff`)

- **Rotator:** 3 real multipliers instead of 4:
  k1 = c(a+b) + half, k2 = a(d-c), k3 = b(c+d), re = k1 - k3,
  im = k1 + k2. The sums use the DSP48E1 pre-adder and the P cascade, and
  the rounding constant goes into the DSP. The arithmetic is exact before the
  single rounding, so the result does not change.
- **Preadder bias:** each butterfly output contains x0 exactly once and all
  adds are exact. The half-LSB exit bias is thus added once to x0, and the
  per-output round adders disappear (10 in a radix-2/3/5 preadder, 6 in
  radix-2/3, 4 in radix-2). An integer replica found no mismatch in 180000
  vectors, including full-scale corners.
- **DSP pre-adders:** one adder level of the preadder moves into the DSP
  pre-adder (t1(2), t1(5) in radix-2/3/5; x1 - x2 in radix-2/3).
- **Computed:** DSP 72 -> 62 (10 rotators x 3 instead of x 4).
- **Estimated:** LUT about -1.3k to -2.7k. Latency unchanged. The GHDL netlist
  shows about +1270 untrimmed FF bits in the preadders and rotators (DSP
  operand registers). Vivado puts most of them into the DSPs, but this is
  not proven.
- **Timing:** removes one carry chain from each preadder output path,
  including the unregistered `i_sample` path into slot 0.
- **Risk:** Vivado must infer the pre-adder and the cascade. Check the DSP
  report. The fallback is the UG901 complex-multiplier template or a direct
  `DSP48E1` instance.
- **Files:** `mr_fft_rotator.vhd`, `mr_fft_preadder.vhd`.

### 03: Control decode (`03_control_demux_phase_decode.diff`)

- **Demux zeroing removed:** the input demux of the radix-2/3 and
  radix-2/3/5 stages set the not-selected FIFO inputs to zero (648 gated
  bits). A FIFO stores data only on its write enable, so all delay FIFOs can
  take `input_sample` directly. The slot-8 phase register drove 302 loads on
  the worst path; this drops to about 15.
- **Registered phase decode:** `mr_fft_phase_delay_gen` gives a registered
  one-hot fill phase and a registered "last phase" flag, calculated from the
  next counter value. The write enables and `o_ready` use them directly.
- **Delay - 1 in the table:** the stage stores delay - 1 and removes
  duplicate registers and compare circuits.
- **Estimated:** LUT about -400 to -900, FF about -40 to -230 net. The worst
  path (slot 8 phase counter to LUTRAM write enable) gets about 0.8 to 1.3 ns
  more slack.
- **Files:** `mr_fft_stage.vhd`, `mr_fft_phase_delay_gen.vhd`.

### 04: LUTRAM FIFO (`04_lut_fifo.diff`)

- **Idea:** a new `fifo_lut` for all FIFOs with RAM style `distributed`
  (44 of 59 FIFOs). LUTRAM reads asynchronously, so `rd_q` and `mid` are not
  necessary: one head register loads from the memory, or from the input when
  the memory is empty. The 15 LUTRAM result FIFOs (slots 6 to 10) have no
  head register at all. Block-RAM FIFOs keep `fifo_fwft`.
- **Computed:** FIFO FF bits in the GHDL netlist 7552 -> 3175 (-4377). Cycle
  counts, first-output latency and input stalls are identical to the
  baseline (throughput probe for N = 12, 60, 1500, 2916, 3240, with and
  without gaps).
- **Estimated:** LUT about -1.6k to -2.1k (multiplexers and control).
- **Side effect:** these FIFOs never drop `o_rd_valid` while they hold a
  word, so limitation R6 disappears for them.
- **Open item:** `fifo_lut` has no unit testbench yet. `tb_fifo_fwft` can be
  reused with a generic for the entity.
- **Files:** new `fifo_lut.vhd`, `mr_fft_fifo.vhd`, `mr_fft_stage.vhd`,
  `scripts/Makefile`.

## 9.3 Tier 2: bit-exact, designed but not verified here

**N0 (applied 2026-12-07): power-of-two ROM segments.** The calibrated BRAM
model ([Implementation, section 7.4](implementation.md#block-ram-estimate-model-of-the-vivado-mapping))
shows that Vivado rounds each memory depth up to a power of two. The slot-1
ROM (4345 words) thus uses 9 RAMB36. Two ROM arrays per slot (a power-of-two
part and the rest), selected by the address MSB, give 20.5 -> 15 tiles for
the current RTL, bit-exact, for a 36-bit 2:1 multiplexer per split ROM
(`f_split` in `twiddle_rom.vhd`, slots 1, 3, 5).
The tile numbers in N1 and N2 below were estimated from word counts before
this model existed; re-evaluate them with `scripts/bram_estimate.py`.

| # | Item | Estimated saving | Cost and risk |
|---|---|---|---|
| N1 | **Dual-port ROM sharing**: after 01, every slot table is a stride subset of a slot-0 master, so one true-dual-port BRAM can serve the slot pairs (0,1), (2,3) and (5,6). The best pairing was found by exhaustive search. | Twiddle BRAM 12.0 -> 8.5 tiles (-3.5) | ROM memory moves into `mr_fft_chain`; Vivado must infer a 36-bit TDP ROM (fallback XPM with a .mem file). Medium risk, 1.5 to 2 days. |
| N2 | **Small LUT ROMs** for slot 7 (111 words) and slot 4 (176 words) | -1 tile | About +164 LUT. `C_TW_LAT` drops from 6 to 5 in those slots (about -37 FF each). |
| N3 | **Small X0 result FIFO** (X0 drains first, so min(D+5, 32) words are enough) with its own credit. A patch exists in the FIFO review scratch area, not in `ppa_patches/`. | -0.5 tile (slot 5), -48 LUTRAM | More input stalls with gaps; total cycles unchanged. The tile is real only if another RAMB18 is also freed. |
| N4 | **Twiddle pipeline -1 cycle**: with the octant level fixed (after 01), the conjugate and quarter folds fit one cycle. | About -50 FF per slot, -1 cycle latency | Low to medium risk. |
| N5 | **Registered credit flags** (`out_credit_ok`, `res_credit_ok` from the next counter value) | Removes 1 logic level from the drain path, expected to be the next critical path | +2 FF per stage |
| N6 | **Scaler**: drive the skid from the P register, remove stage C | -36 FF, -1 cycle | Low risk |
| N7 | **Cap-0 twiddle folds**: k <= N/2 - 1 in radix-2 slots, so the conjugate fold never runs; fold width `C_WW` is 3 bits wider than necessary | About -190 LUT, -75 FF | Low risk |
| N8 | **Central config decode in one RAMB36** loaded at COMMIT | About -390 LUT, -100 FF | +1 RAMB36. Medium-high risk (interfaces change). Only if LUTs are the limit. |
| N9 | **Input register slice** (AXI-Stream skid on the 37 used input bits) and a registered `o_last` | Adds about 76 FF, 40 LUT | Makes the system-level I/O timing safe (today `i_sample` goes unregistered into the slot-0 butterfly). |

## 9.4 Tier 3: changes the numerical result

These items need model changes, new golden vectors and an SQNR check. X1 and
X2 are applied (2026-12-07): DSP 62 -> 53, twiddle ROM words 10319 -> 7385,
worst-case SQNR 42.9 -> 52.0 dB ([Fixed-point design](fixed_point.md#46-accuracy)).

| # | Item | Computed effect | Notes |
|---|---|---|---|
| X1 | **Radix-2² pairs** (slots (0,1), (2,3), (4,5)) with a new placement for an odd number of 2s | Rotators 10 -> 7; DSP -12 alone, 53 total together with the Gauss rotator; ROM words -30 % alone (only about 1 tile after 01 + N1); FIFO words +192 (no extra BRAM) | The first stage of a pair multiplies only by (-j)^(pq) (swap and negate). The twiddle of the second stage is read from the table of the first. One twiddle rounding replaces two. Verified numerically for N = 12, 48, 120, 576, 3072 (float). Medium effort. |
| X2 | **Balanced scaling schedule** (radix-3 shifts 1 or 2, radix-5 shifts 2 or 3) | Worst-case SQNR 42.8 -> 51.9 dB (+9.1 dB), mean 56.2 -> 59.9 dB (noise, 8 frames, 53 sizes) | The scaler stays. Alternatively, keep the accuracy and narrow the data to 16 bits (balanced 16-bit: 39.9 dB, 2.9 dB below today's worst case), which reduces LUTRAM and adder widths by about 11 %. |

## 9.5 Rejected candidates

| Candidate | Reason |
|---|---|
| Constant multipliers (k2 to k6) in LUTs instead of DSPs | 30 DSPs would cost about 3.8k LUTs. One DSP is worth about 242 LUTs on this device. |
| Write-back of X1..X(r-1) into the delay FIFOs (no result FIFOs) | The 3-cycle preadder pipeline breaks the FIFO order. At small delays the throughput falls (about -50 % at D = 1). A hybrid design is complex. Only if BRAM becomes the limit. |
| One cos-only table read twice, or narrower ROM words | No BRAM gain: the words still need a 36-bit lane. |
| Phase accumulator or interpolated twiddles | Not bit-exact and needs extra complex multipliers (+20 to 40 DSP) for at most about 4 tiles. |
| Chain-wide ROM pool with a crossbar | Theoretical floor about 5 tiles, but about 1000 LUT of crossbar and long routes. |
| Remove the final scaler | Breaks the X/N convention for 2 DSPs. |
| Other slot orders or capability mixes | 11 slots with (5, 3, 3) and the order 2-3-5 has the fewest FIFO words (5439) and DSPs of all evaluated orders. The thesis reverse order needs 17561 words. |
| Smaller skid credit window, SRL FIFOs, FIFO packing | Saves nothing or less than its cost (skids already round up to a 32-deep RAM32M). |

## 9.6 Power notes

- The twiddle BRAMs read on every clock. A read enable from the twiddle
  valid pipeline stops reads in idle and bypassed slots.
- In bypassed slots and on fill beats, the preadders still toggle with the
  input sample. A clock enable on the first preadder register (from the
  joint beat) stops this.
- Patch 04 cuts FIFO register toggling by about two thirds.
- Per-stage clock gating (BUFGCE) is not worth it.

## 9.7 Recommended next steps

1. Apply patches 01 to 04 (see [`ppa_patches/README.md`](ppa_patches/README.md)),
   add a `fifo_lut` unit test, and run the regression.
2. Run Vivado 2022.2 on XC7Z020-1 and compare with `hw/*.rpt`. Check the DSP
   report for the Gauss rotator cascade and the BRAM report for the ROMs.
3. Implement N1 (dual-port ROM sharing), N2, N5 and N9.
4. Decide on X1 (radix-2²) and X2 (balanced schedule) together, because both
   need new golden vectors and an SQNR sweep.
