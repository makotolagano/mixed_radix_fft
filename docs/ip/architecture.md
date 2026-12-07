# 3. Architecture

This document describes the internal design of the IP. It follows the RTL
hierarchy from the top down. All numbers are for the default package constants
(`c_fft_size_base = 12`, `c_max_fft_size = 3300`) and `G_PIPELINE = true`.

## 3.1 Hierarchy

```
mr_fft_top_wrap                      (active-low reset wrapper)
└── mr_fft_top                       AXI4-Lite registers, COMMIT/CANCEL, IFFT swap, framing, in-flight counter
    ├── mr_fft_chain                 11 slots, ready/valid links
    │   └── mr_fft_stage  x 11       one SDF stage per slot (capability 0, 1 or 2)
    │       ├── mr_fft_phase_delay_gen  x 2   input-side and output-side counters
    │       ├── mr_fft_control              radix mask, preadder mode
    │       ├── mr_fft_fifo  x (r_max - 1)  delay FIFOs
    │       ├── mr_fft_fifo  x r_max        result FIFOs (capability 1 and 2 only)
    │       ├── mr_fft_preadder             radix-2/3/5 butterfly
    │       ├── twiddle_rom                 grouped octant twiddle ROM (not in delay-1 stages
    │       │                               and not in radix-2² pair-first slots 0, 2, 4)
    │       ├── mr_fft_rotator              3-multiplier complex multiplier (same condition)
    │       └── mr_fft_fifo                 output skid FIFO
    └── mr_fft_scaler                x 2^shift / N, output skid FIFO

mr_fft_fifo = complex wrapper: fifo_fwft for block RAM FIFOs, fifo_lut for
              distributed FIFOs (both show-ahead)
```

Packages:

| Package | File | Contents |
|---|---|---|
| `mr_fft_pkg` | `rtl/src/mr_fft_pkg.vhd` | Fixed-point widths, record types (`t_cmplx`, ...), butterfly constants k2 to k6, size and slot functions, latency functions, complex operators |
| `mr_fft_cfg_pkg` | `rtl/src/mr_fft_cfg_pkg.vhd` | Constants calculated from the functions: `c_num_configs`, `c_fft_sizes`, `c_fft_scales`, slot counts |
| `twiddle_pkg` | `rtl/src/twiddle_pkg.vhd` | Grouped twiddle ROM content (`f_grp_*`), per-config base, size and stride tables |

Other files: `mr_fft_stage_synth.vhd` is a wrapper that elaborates one slot
alone (for synthesis experiments). `rtl/legacy/` holds old blocks and
testbenches that the IP and the regression do not use.

## 3.2 Algorithm

### 3.2.1 Mixed-radix decimation in frequency

The chain factorizes N into radices r_1, r_2, ..., r_m in ascending order
(all 2s, then all 3s, then all 5s). Stage i receives a sub-transform of size
N_i = r_i x r_{i+1} x ... x r_m. With D_i = N_i / r_i, a stage:

1. splits each block of N_i samples into r_i arms of D_i samples,
2. calculates an r_i-point DFT (the butterfly) on the samples
   x[k], x[k + D_i], ..., x[k + (r_i - 1) D_i] for each k = 0 .. D_i - 1,
3. multiplies butterfly output p at position k by the twiddle factor
   W_{N_i}^{p*k}, with W_N = exp(-j*2*pi/N),
4. sends the r_i output blocks one after the other (block 0 first).

Each output block is then an independent sub-transform of size N_i / r_i for
the next stage. The last stage has D = 1 and needs no twiddle. The output of
the chain is in mixed-radix digit-reversed order
([Interfaces, section 2.6](interfaces.md#26-output-order-digit-reversal)).

Because each stage uses its own sub-size N_i, all stages use the same twiddle
rule (`stage_index = 0` in the model). A stage does not need to know its
position in the chain.

### 3.2.2 Single-path delay feedback (SDF)

The SDF form needs one sample per clock and no frame buffer. A stage stores
the first r - 1 arms (D samples each) in delay FIFOs. When the last arm
arrives, each new sample and the r - 1 FIFO heads make one butterfly input.
The stage stores the r butterfly outputs and sends them in block order. One
input sample per cycle gives one output sample per cycle.

### 3.2.3 Radix-2-squared (radix-2^2) pairs

Two radix-2 DIF stages in a row (sizes N and N/2) can share their twiddles.
For the first stage, output block p (p = 0, 1) at position k = k' + q x N/4
(q = 0, 1) is rotated by

```
W_N^(p k) = W_N^(p k') x W_N^(p q N/4) = W_N^(p k') x (-j)^(p q)
```

The second stage combines the positions k' and k' + N/4 of each block, so the
factor W_N^(p k') is the same for both inputs of its butterfly. It can thus
move behind the second butterfly, where it joins the twiddle of the second
stage, W_(N/2)^(p2 k') = W_N^(2 p2 k'):

- **First stage of the pair ("trivial"):** only (-j)^(p q): X1 positions
  k >= N/4 are multiplied by -j (re' = im, im' = -re). This is exact. The
  stage has no twiddle ROM and no rotator.
- **Second stage of the pair ("deferred"):** output arm p2, position k' of
  the block with parity q (q = which half of the first-stage output the block
  is) is rotated by W_N^((q + 2 p2) k'), from the twiddle table of the first
  stage size N.

The result is the same DFT; one twiddle rounding replaces two. With
`c_use_r22 = true` (default) slots (0,1), (2,3) and (4,5) form pairs, so
slots 0, 2 and 4 have no ROM and no rotator. `DEFAULT_R22` in
`model/mr_fft_ip.py` must agree with `c_use_r22`.

## 3.3 Chain and slot placement

### 3.3.1 Slot count and capability

`mr_fft_chain` instantiates `c_num_slots` stages. The package functions
calculate the slot count from the factor counts of all supported sizes:

| Function | Rule | Value |
|---|---|---:|
| `f_num_r235_slots` | max number of 5s in any N | 3 |
| `f_num_r23_slots` | max (number of 3s + 5s) - radix-2/3/5 slots | 3 |
| `f_num_r2_slots` | max (number of 2s + 3s + 5s) - other slots | 5 |
| `f_num_slots` | sum | 11 |

Slots 0 to 4 have capability 0 (radix-2), slots 5 to 7 capability 1
(radix-2/3), slots 8 to 10 capability 2 (radix-2/3/5). A slot of higher
capability can also compute a lower radix.

### 3.3.2 Placement rule

`f_slot_configs(slot)` gives the `(radix, size)` of each of the 53 configs at
one slot. For each N:

1. The 2s go to slots 0, 1, 2, ... (one per slot). With radix-2² pairs, an
   odd number of 2s below 6 puts the last 2 on the second slot of the next
   pair, and leaves the first slot of that pair in bypass (a = 3: slots 0, 1,
   3; a = 5: slots 0 to 3 and 5). Every active slot 0, 2 or 4 is then followed
   by a radix-2 slot.
2. The 3s start at slot 5 (the first radix-2/3 slot), or after the last 2 if
   that slot is higher.
3. The 5s start at slot 8 (the first radix-2/3/5 slot), or after the last 3
   if that slot is higher.
4. A slot with no factor gets `(radix => 1, size => 1)`: bypass.
5. `size` at a slot is the product of the radices from this slot to slot 10.

`f_placement` in `mr_fft_pkg.vhd` implements the rule; `placement()` in
`model/mr_fft_ip.py` is its mirror. Assertions check that the radices
multiply back to N, that each radix fits the capability of its slot, and
the pair rule.
Examples (see the full table in
[Interfaces, section 2.5](interfaces.md#25-configuration-table)):

| N | Slots 0 to 10 | Comment |
|---:|---|---|
| 12 | `22---3-----` | 8 of 11 slots in bypass; slots 0, 1 form a radix-2² pair |
| 24 | `22-2-3-----` | Three 2s: slot 2 bypassed, slot 3 is a normal radix-2 stage |
| 96 | `2222-23----` | Five 2s: slot 4 bypassed, the fifth 2 on slot 5 |
| 300 | `22---3--55-` | 2s at the head, 3 at slot 5, 5s at slots 8 and 9 |
| 1536 | `2222222223-` | 2s also fill radix-2/3 and radix-2/3/5 slots |
| 2916 | `22---333333` | 3s fill slots 5 to 10 |

### 3.3.3 Why radix-2 first

The storage of an SDF chain is in the first stages: the delay of stage i is
N_i / r_i, and it gets smaller at each stage. A radix-2 stage has 1 delay
FIFO. A radix-2/3/5 stage has 4 delay FIFOs and 5 result FIFOs. The chain puts
the stages with many FIFOs at the end, where the FIFOs are short. The thesis
(section "Order of Stages and Memory Budget") shows that the reverse order
needs about 3 times more FIFO words and 4 times more block RAM.

### 3.3.4 Per-slot parameters

Values from the package functions. "Configs" is the number of the 53 sizes
that use the slot (the others bypass it).

| Slot | Cap. | Radices | Configs | Largest (r, N_i) | Delay FIFOs | Result FIFOs | Skid | FIFO RAM style | Twiddle ROM words | ROM style |
|---:|---:|---|---:|---|---|---|---:|---|---:|---|
| 0 | 0 | 2 | 53 | (2, 3240) | 1 x 1620 | - | 15 | block | none (radix-2² first) | - |
| 1 | 0 | 2 | 53 | (2, 1620) | 1 x 810 | - | 15 | block | 4345 | block |
| 2 | 0 | 2 | 27 | (2, 768) | 1 x 384 | - | 15 | block | none (radix-2² first) | - |
| 3 | 0 | 2 | 39 | (2, 810) | 1 x 405 | - | 15 | block | 1229 | block |
| 4 | 0 | 2 | 12 | (2, 192) | 1 x 96 | - | 15 | distributed | none (radix-2² first) | - |
| 5 | 1 | 2, 3 | 53 | (3, 729) | 2 x 243 | 3 x 248 | 15 | block | 1270 | block |
| 6 | 1 | 2, 3 | 42 | (3, 243) | 2 x 81 | 3 x 86 | 15 | distributed | 323 | block |
| 7 | 1 | 2, 3 | 29 | (3, 81) | 2 x 27 | 3 x 32 | 15 | distributed | 111 | block |
| 8 | 2 | 2, 3, 5 | 39 | (5, 125) | 4 x 25 | 5 x 30 | 14 | distributed | 87 | auto |
| 9 | 2 | 2, 3, 5 | 18 | (5, 25) | 4 x 5 | 5 x 10 | 14 | distributed | 20 | auto |
| 10 | 2 | 3, 5 | 4 | (5, 5) | 4 x 1 | 5 x 6 | 14 | distributed | none | - |

- Delay FIFO depth = `get_delay_cnt(G_CONFIGS)` = N_i / r of the largest N_i.
- Result FIFO depth = delay + preadder latency + 2 (`C_RESULT_DEPTH`).
- Skid depth = twiddle latency + rotator latency + 4 (`C_SKID_DEPTH`).
- FIFO RAM style = `f_ram_style(delay)`: `block` for 128 words or more
  (`fifo_fwft`), else `distributed` (`fifo_lut`). The skid FIFOs are always
  `distributed`.
- Twiddle ROM words = one octant table per "master" size of the slot (a
  size that divides no other size of the slot); the other sizes read a
  master table at a stride, see [section 3.7](#37-twiddle-rom-twiddle_rom-twiddle_pkg).
- Slot 10 has delay 1. It only multiplies by W^0 = 1, so it has no twiddle
  ROM and no rotator (`C_NEED_ROT = false`). Slots 0, 2 and 4 are radix-2²
  pair-first stages: also no ROM and no rotator.
- Slots 1, 3 and 5 read twiddles of size 2N for the configs where they are
  the second stage of a pair, so their tables are the tables of the slot
  before them.
- Totals: 7385 ROM words (10319 without radix-2², 16658 with one table per
  size) and 5631 FIFO words (5439 without radix-2²; the extra words do not
  change the BRAM count).

## 3.4 Stage (`mr_fft_stage`)

### 3.4.1 Generics and ports

| Generic | Description |
|---|---|
| `G_CAPABILITY` | 0 radix-2, 1 radix-2/3, 2 radix-2/3/5 |
| `G_CONFIGS` | `t_config_arr`: `(radix, size)` per config index. Radix 1 = bypass. |
| `G_PIPELINE` | Preadder and rotator register stages. Capability 0 keeps a combinational preadder. |
| `G_TWIDDLE_ROM_STYLE` | `rom_style` of the twiddle table. `block` adds a BRAM output register (+1 cycle). |
| `G_FIFO_RAM_STYLE` | `ram_style` of the delay and result FIFOs |
| `G_SHIFTS` | Exit shift per config (1, 2, 3), from `f_slot_shifts`. Default: from the radix (1/2/3). |
| `G_ROT_MODE` | 1 = radix-2² pair-first stage (capability 0 only): -j rotation only, no ROM, no rotator. Default 0. |
| `G_TW_DEFER` | Per config: 1 = second stage of a radix-2² pair (deferred twiddle from the 2N table), from `f_slot_tw_defer`. Default: all 0. |

Ports: `i_config_sel` (index into `G_CONFIGS`), `i_sample`/`i_valid`/`o_ready`
(input), `o_sample`/`o_valid`/`i_ready` (output). The data type is `t_cmplx`.

### 3.4.2 Capability 1 and 2 datapath

```mermaid
flowchart LR
    IN(["i_sample"]) --> DMX{"demux<br/>by phase"}
    DMX -- "phase 0" --> F0["delay FIFO 0"]
    DMX -- "phase 1" --> F1["delay FIFO 1"]
    DMX -- "phase 2, 3<br/>(cap 2)" --> F23["delay FIFO 2, 3"]
    IN -- "last phase" --> PA
    F0 --> PA["preadder<br/>(3 cycles)"]
    F1 --> PA
    F23 --> PA
    PA -- "X0" --> R0["result FIFO 0"]
    PA -- "X1" --> R1["result FIFO 1"]
    PA -- "X2..X4" --> R2["result FIFO 2..4"]
    R0 --> OMX{"mux<br/>by out_phase"}
    R1 --> OMX
    R2 --> OMX
    OMX --> AL["align delay<br/>C_TW_LAT"] --> ROT["rotator<br/>(5 cycles)"] --> SK["skid FIFO"] --> OUT(["o_sample"])
    OMX -. "exponent p*k" .-> TW["twiddle ROM<br/>(5 or 6 cycles)"] --> ROT
```

Input side (counters `phase`, `delay_cnt` advance on each accepted input
beat that is not a bypass beat):

| Phase | Action on an accepted input sample | `o_ready` condition |
|---|---|---|
| 0 .. r - 2 (fill) | Write the sample into delay FIFO `phase` | That FIFO is not full |
| r - 1 (joint) | Use the sample and the heads of FIFOs 0 .. r - 2 as the butterfly input. Pop those heads. After the preadder latency, write the r outputs into result FIFOs 0 .. r - 1. | Result credit available |

Output side (counters `out_phase`, `out_delay_cnt` advance on each drained
word):

1. `out_phase` = p selects result FIFO p. The stage sends block 0 (D words),
   then block 1, up to block r - 1.
2. A drain beat occurs when the head of FIFO p is valid and the skid FIFO has
   credit. The word goes into an alignment delay of `C_TW_LAT` cycles.
3. In the same cycle, the twiddle exponent `tw_exp` goes to the twiddle ROM.
   (For a deferred radix-2 config in slot 5, arm p of an output block with
   parity q uses (q + 2p) x stride instead of p x stride; `out_par` is the
   parity of the output block.)
   The exponent is in the domain of the master table: `tw_exp` starts at 0 at
   each arm and increases by p x stride at each drain beat (register
   `arm_inc`, which grows by the stride at each arm boundary), so it is
   p x k x stride for position k ([section 3.7](#37-twiddle-rom-twiddle_rom-twiddle_pkg)).
4. The rotator multiplies the word by the twiddle. The result goes into the
   skid FIFO, which drives `o_sample` and `o_valid`.

The input sample goes to the data input of all delay FIFOs. The registered
one-hot fill phase (`fill_oh` from `mr_fft_phase_delay_gen`) gives the write
enable, so no demultiplexer is necessary.

In the joint phase, the stage does not check that the delay FIFO heads are
valid. It relies on the show-ahead timing of the FIFOs (a written word is
visible 1 cycle later), which is always shorter than one arm of D samples.
A simulation assertion (`PROC_POP_CHECK`) checks it. If you change the FIFO
latency, check this condition again.

The input side does not look at `i_ready`. Only the FIFO space and the credits
connect the two sides.

### 3.4.3 Capability 0 datapath

A radix-2 slot has one delay FIFO and no result FIFOs. It uses the classical
SDF feedback:

| Phase | Action | `o_ready` condition |
|---|---|---|
| 0 (fill) | Write the sample into the delay FIFO | FIFO not full |
| 1 (joint) | Butterfly of the FIFO head and the sample. X0 goes to the rotator now (W^0). X1 goes back into the same delay FIFO. | Skid credit, and no stored X1 block (`pending = 0`) |

After the last joint beat of a block, `pending` is 1. The output side then
sends the stored X1 block through the rotator with exponent k x stride (it
increases by the stride of the master table at each word).
`pending` goes to 0 after the last X1 word. The next fill phase can occur at
the same time as the X1 drain, so the stage still accepts one sample per
cycle. The capability 0 butterfly is combinational in the stage
(`C_PIPELINE = false`), so X0 and the FIFO write-back have no extra latency.

**Radix-2² modes** ([section 3.2.3](#323-radix-2-squared-radix-22-pairs)):

- Pair-first (`G_ROT_MODE = 1`, slots 0, 2, 4): no ROM and no rotator. X0
  goes out unchanged. A flag `q_r` becomes 1 after X1 position D/2 - 1
  (`half_last_r`), and for the rest of the X1 block the word is multiplied
  by -j (`neg_j`: re' = im, im' = -re with wrap).
- Deferred (`G_TW_DEFER = 1` for the config): `in_par` is the parity of the
  input block (toggles after each joint phase). X0 of a block with parity 1
  gets the exponent k x stride (`x0_exp`), X0 of a block with parity 0 gets 0.
  The stored X1 block keeps its parity in `x1_par` and gets
  (x1_par + 2) x k x stride (steps `tw_stride3` or `tw_stride2`). The twiddle
  table is the one of size 2N.

### 3.4.4 Flow control and credits

| Counter | Increment | Decrement | Limit | Protects |
|---|---|---|---|---|
| `res_outstanding` | each joint beat | each drain beat of the last block (`out_phase = r - 1`) | `C_RESULT_DEPTH` = D + `C_PRE_LAT` + 2 | All result FIFOs (FIFO r - 1 drains last, so it holds the most words) |
| `out_credit` | each rotator launch, or each bypass input beat | each output beat (`o_valid` and `i_ready`) | `C_SKID_DEPTH` = `C_TW_LAT` + `C_ROT_LAT` + 4 | The skid FIFO, including the words in the alignment delay and the rotator |

The credit limits make sure that no FIFO overflows. The `o_full` outputs of
the result and skid FIFOs are not used. The `fifo_fwft` memory drops a write
when it is full, so a wrong credit limit would lose data without an error.

### 3.4.5 Configuration, reconfiguration and bypass

- `i_config_sel` goes into a register (`config_sel`). The next registers hold
  `config`, `bypass` (radix < 2), `config_delay` (from `C_DELAY_TBL`),
  `radix_m1` and `delay_last_r`. All per-beat compares start from flip-flops.
- `config_sel` is clamped to the table length for the stage tables
  (`cfg_idx`). The raw `config_sel` goes to `twiddle_rom`, which clamps it
  in the same way. The top also clamps `CONFIG_SEL` at the register write.
- `C_DELAY_TBL` uses modulo encoding: a delay equal to 2^width is stored as 0.
  The "delay - 1" compares still give the correct wrap value.
- After `i_config_sel` changes, `o_ready` is low for 4 cycles: the cycle of
  the change, then 3 cycles while the `cfg_settled` shift register fills. The
  same occurs after reset.
- The counters are not reset at a reconfiguration. After whole frames and a
  full drain, all counters are back at 0, `pending` is 0 and all FIFOs are
  empty. This is the reason for the "whole frames only" rule.
- Bypass (`radix = 1`): the core sees no beats. Each input sample goes
  directly into the skid FIFO, so the stage is a registered pass-through.
  `o_ready` follows the skid credit.

## 3.5 Preadder (`mr_fft_preadder`)

### 3.5.1 Function

The preadder is a reconfigurable radix-2/3/5 butterfly with 5 inputs and
5 outputs. It is a Winograd-style structure that shares adders between the
radices. The constants are:

| Constant | Value | Type |
|---|---|---|
| k1 | -1/4 (shift, no multiplier) | real |
| k2 | (cos(2π/5) - cos(4π/5)) / 2 ≈ 0.559017 | real |
| k3 | j (sin(4π/5) - sin(2π/5)) ≈ -j 0.363271 | imaginary |
| k4 | -j sin(4π/5) ≈ -j 0.587785 | imaginary |
| k5 | j (sin(4π/5) + sin(2π/5)) ≈ j 1.538842 | imaginary |
| k6 | -√3 / 2 ≈ -0.866025 | real |

Radix-5 data flow (x0 to x4 inputs):

```
t1 = (x1 + x4) + (x2 + x3)        a = (x1 + x4) - (x2 + x3)
u  = x1 - x4                      v = x2 - x3
X0 = x0 + t1
m  = x0 - t1/4 + k2*a             (s0 = "10": shift by 2 = x 1/4)
p  = k3*u + k4*(u + v)            q = k5*v + k4*(u + v)
X1 = m + p        X4 = m - p
X2 = m' + q       X3 = m' - q     with m' = x0 - t1/4 - k2*a
```

Radix-3 uses the same tree with x3 = x4 = 0. The k2 multiplier changes to k6
and its product is multiplied by j:
`X0 = x0 + (x1 + x2)`, `X1,2 = x0 - (x1 + x2)/2 ± j k6 (x1 - x2)`.
Radix-2 uses only `X0 = x0 + x1`, `X1 = x0 - x1`.

### 3.5.2 Mode select

`mr_fft_control` sets the mode from the radix of the active config:

| Radix | `s0` | `s1` | Inputs used | Default exit shift |
|---:|---|---|---|---:|
| 2 | `00` | `0` | x0 = FIFO 0, x1 = input | 1 |
| 3 | `01` | `0` | x0, x1 = FIFO 0, 1; x2 = input | 2 |
| 5 | `10` | `1` | x0 .. x3 = FIFO 0 .. 3; x4 = input | 3 |

The stage ties the unused inputs to 0 (see `GEN_PREADDER_INPUTS_*` in
`mr_fft_stage.vhd`). The preadder port `i_shift` overrides the default exit
shift: `"00"` = default, `"01"`, `"10"`, `"11"` = 1, 2, 3 bits. The stage
drives it from `G_SHIFTS` (balanced schedule,
[Fixed-point design, section 4.4](fixed_point.md#44-scaling-schedule)).

### 3.5.3 Capability variants and pipeline

| Capability | Generate | Multipliers (DSP48E1) | Latency (pipelined) |
|---:|---|---|---:|
| 2 | `GEN_235_PIPE` | k6/k2 shared complex x real, k3, k4, k5: 8 DSP | 3 |
| 1 | `GEN_23_PIPE` | k6: 2 DSP | 3 |
| 0 | `GEN_2` (stage forces combinational) | none | 0 in the stage |

Pipeline cuts of the capability 2 variant:

1. Cut 1: the input adder levels, in s5.18. x0 gets the exit rounding bias
   here (see below).
2. Cut 2: the t2 sums and the raw coefficient products with the product
   rounding bias. The last adder level in front of the k6/k2 and k4 products
   (t1(2), t1(5)) is in the DSP pre-adders. Vivado puts the product registers
   into the DSP M/P registers.
3. Cut 3: trim of the products to s6.22, the j multiply and the t3 adds.
4. Output (combinational from cut 3): the radix-dependent output sums, the
   exit shift and the truncation to s2.16.

**Single exit bias.** Every butterfly output contains x0 exactly once, and
all adds are exact. The half-up exit rounding (add 2^(s-17) for the exit
shift s, then truncate) thus needs the bias only once: it is added to x0 at
the input (`f_exit_bias`), and `f_exit_round` only shifts and truncates. The
result is identical to one rounding adder per output.

The arithmetic is the same with and without `G_PIPELINE`.
[Fixed-point design](fixed_point.md) gives the widths.

## 3.6 Rotator (`mr_fft_rotator`)

The rotator calculates `o_sample = i_sample * i_twiddle` with 3 real
multipliers (Gauss form), for `(a + jb)(c + jd)`:

```
k1 = c (a + b) + half      k2 = a (d - c)      k3 = b (c + d)
re = k1 - k3 = ac - bd + half
im = k1 + k2 = ad + bc + half
```

The products are exact and the sum is calculated in full precision, so the
single half-up rounding gives the same result as the 4-multiplier form.

| Stage | Register | DSP48E1 mapping |
|---|---|---|
| 1 | operands a, b, c, d | A/B/D input registers |
| 2 | K1 pre-adder a + b; delayed operands of K2/K3 | AD register |
| 3 | K1 product; K2/K3 pre-adders d - c, c + d | M; AD |
| 4 | k1 with the rounding bias (C port); K2/K3 products | P; M |
| 5 | re = k1 - k3 (PCIN cascade), im = k1 + k2 (C port); the output is a bit select | P |

Latency is 5 cycles (`rotator_latency(true)`). A valid bit moves in parallel.
There are no clock enables. With `G_PIPELINE = false` the rotator is the
combinational `*` operator of `mr_fft_pkg`, with the same result.

## 3.7 Twiddle ROM (`twiddle_rom`, `twiddle_pkg`)

### 3.7.1 Storage (grouped tables)

The sizes of a slot divide each other often (for example 12, 24, 48 and 96
in slot 4 all divide 192). A twiddle of a size N that divides M is also a
twiddle of M: W_N^k = W_M^(k M/N). The ROM thus stores tables only for the
**master** sizes of the slot: the sizes that divide no other size of the
slot (`f_grp_*` functions in `twiddle_pkg`).

- For each master size M, the virtual size is V = lcm(M, 4). The table holds
  the octant W_V^n for n = 0 .. V/8 (V/8 + 1 words). Because V is a multiple
  of 4, every table has the octant form and the folds are the same for all
  configs (no quarter or half levels).
- A config of size N reads the table of a master M with N | M, at the
  exponent k x s, with the stride s = V/N. The stage calculates the scaled
  exponent itself (`G_PRESCALED = true`): it adds the stride instead of 1
  ([section 3.4.2](#342-capability-1-and-2-datapath)).
- The twiddle codes are the same as with one table per size: the angles are
  the same, and no value is near a rounding tie (closest: 9.2e-5 LSB), so the
  round-to-nearest codes are identical. An exhaustive check of all
  (slot, N, k) found no difference.

Each word is `re & im`, 2 x 18 bits, s2.16, rounded to nearest at
elaboration. Per-config tables hold the base address of the master table,
V and the stride. The ROM is a signal with an initial value, so Vivado can
map it to block RAM.

**Power-of-two split.** Vivado rounds the depth of a block memory up to a
power of two. When a `block` ROM is not a power of two deep and the split
needs fewer block RAMs (`f_split`, cost rule of
[Implementation, section 7.4](implementation.md#block-ram-estimate-model-of-the-vivado-mapping)),
the table is stored in two arrays: `rom_lo` (the first 2^k words) and
`rom_hi` (the rest). Both are read with the low k address bits; address bit
k, delayed with the data, selects the word after the read and the optional
BRAM output register. The latency does not change. Slots 1, 3 and 5 use the
split (4096 + 249, 1024 + 205, 1024 + 246 words). [Section 3.3.4](#334-per-slot-parameters) gives the
words per slot (10319 in total, 16658 with one table per size).

### 3.7.2 Reconstruction

The ROM folds the scaled exponent k (0 .. V - 1) to a stored index, a
conjugate flag and a unit factor j^m. The reconstruction uses only negation
and swap:

1. **Conjugate fold** (k > V/2): k' = V - k, conjugate.
2. **Quarter fold** (k' > V/4): k'' = V/2 - k', toggle conjugate, factor -1.
3. **Octant fold** (k'' > V/8): index = V/4 - k'', toggle conjugate,
   factor ±j.
4. Read the word at base + index.
5. Apply the conjugate and the factor j^m with one 4:1 mux per component.

### 3.7.3 Pipeline

| Cycle | Stage |
|---:|---|
| 1 | conjugate fold, register |
| 2 | quarter fold, register |
| 3 | octant fold and base add, address register |
| 4 | ROM read |
| (5) | BRAM output register, only if `G_OUTPUT_REG` (ROM style `block`); with the split, the low/high select follows here |
| 5 (6) | reconstruct, output register |

The stage uses this latency as `C_TW_LAT` (5, or 6 for `block`). The per-config
parameters (base, V, V/2, V/4, V/8, base + V/4) are registered from
`i_config_sel`.

## 3.8 FIFOs (`fifo_fwft`, `fifo_lut`, `mr_fft_fifo`)

`mr_fft_fifo` picks the FIFO from its `G_RAM_STYLE` generic: `fifo_fwft` for
`block`, `fifo_lut` for all other styles. Of the 59 FIFOs, 15 are block RAM
FIFOs (delay and result FIFOs of 128 words or more) and 44 are LUTRAM FIFOs.

### fifo_fwft (block RAM)

`fifo_fwft` is a show-ahead (first-word fall-through) FIFO:

- `o_rd_data` always shows the oldest word. `o_rd_valid` is high when the
  FIFO is not empty. `i_rd_en` pops the word.
- The storage order is `head` -> `mid` -> `rd_q` -> memory. `rd_q` is the
  BRAM output register. `head` and `mid` hide the 2-cycle read latency of the
  memory, so the FIFO can pop one word per cycle.
- A write goes directly into `head` or `mid` if no older word is in `rd_q` or
  the memory. A word written into an empty FIFO is visible 1 cycle later.
- `o_full` is 1 when the memory holds `G_DEPTH` words. The total capacity is
  `G_DEPTH` + 3 words (memory + `rd_q` + `mid` + `head`).
- A write to a full memory is ignored. The stage credits prevent this case.
  In simulation, an assertion (`PROC_OVERFLOW_CHECK`) reports it as an error.
- `o_rd_valid` can be 0 for 1 or 2 cycles while the FIFO holds a word: a word
  that goes into the memory (because an older word is still in `rd_q`) needs
  2 cycles (memory read, `rd_q`) before it can reach `head`. The order and the
  data are always correct (`tb_fifo_fwft`). The stages do not check
  `o_rd_valid` of the delay FIFOs before they pop. The radix-2/3 and
  radix-2/3/5 stages never write and pop a delay FIFO in the same phase, so a
  popped word is always at least D beats old. See
  [Known limitations](limitations.md) for the radix-2 stage.

### fifo_lut (distributed RAM)

LUTRAM has an asynchronous read port, so `fifo_lut` needs no read pipeline:

- `G_OUT_REG = true`: one head register. It loads from the memory, or
  directly from the input when the memory is empty. Capacity `G_DEPTH` + 1.
  Used for the delay FIFOs and the skid FIFOs.
- `G_OUT_REG = false`: `o_rd_data` is the asynchronous memory output.
  Capacity `G_DEPTH`. Used for the LUTRAM result FIFOs, whose head goes to
  the output multiplexer and the alignment delay line.
- In both modes, a word written into an empty FIFO is visible 1 cycle later,
  and `o_rd_valid` never drops while the FIFO holds a word.
- `o_full` is 1 when the memory holds `G_DEPTH` words. A write in the same
  cycle as a pop is accepted also when the memory is full.

Compared with `fifo_fwft`, each LUTRAM FIFO saves the `mid` and `rd_q`
registers (72 FFs) and their multiplexers.

`mr_fft_fifo` packs a `t_cmplx` into 36 bits (real part in bits 35:18,
imaginary part in bits 17:0).

## 3.9 Counters and control decode

`mr_fft_phase_delay_gen` has two counters. On each enable, `delay_cnt` counts
0 .. D - 1. At the wrap of `delay_cnt`, `phase` counts 0 .. r - 1. The stage
gives radix - 1 and delay - 1 as registered quasi-static inputs
(`C_DELAY_TBL` stores delay - 1). The generator also gives registered decode
outputs, calculated from the next counter value:

- `o_delay_last`: `delay_cnt` = D - 1,
- `o_last`: last phase (joint phase on the input side, last block on the
  output side),
- `o_fill_oh`: one-hot fill phase, the write enables of the delay FIFOs.

Each stage has two instances: the input side (enable = core input beat) and
the output side (enable = drain beat). In capability 0, the output-side
counter has one phase, so it counts the X1 block only.

`mr_fft_control` decodes from the active radix:

- `o_radix_mask` = arms in use (`0001` radix-2, `0011` radix-3, `1111`
  radix-5), registered,
- `o_config_s0`, `o_config_s1` = preadder mode, registered.

Its demux and write-enable outputs are not used any more.

## 3.10 Top level (`mr_fft_top`)

### 3.10.1 Commit state

```mermaid
stateDiagram-v2
    [*] --> RUN: reset (active = 0, N = 12)
    RUN --> DRAIN: CTRL write, COMMIT = 1
    DRAIN --> DRAIN: IN_FLIGHT > 0 (input closed)
    DRAIN --> RUN: IN_FLIGHT = 0 and no input beat (apply)
    DRAIN --> RUN: CTRL write, CANCEL = 1
```

"apply" copies the shadow select to the active select, loads the `SCALE`
code and sets the frame counters to 0.

- `commit_pnd` (= `STATUS.BUSY`) closes the input: `o_ready` = chain ready
  and not `commit_pnd`, and the chain sees `i_valid` and not `commit_pnd`.
- `in_flight` counts input beats minus output beats (16 bits).
- At the commit, the top copies `shadow_sel` to `active_sel`, the IFFT shadow
  bit (taken from `CTRL` bit 2 in the COMMIT write) to the active bit, and
  loads `active_scale` from `c_fft_scales`.
- `active_sel` drives `i_config_sel` of all stages directly.
- `CANCEL` (`CTRL` bit 3) clears `commit_pnd`. It has priority over `COMMIT`.
  A `CTRL` write with neither bit does not change `commit_pnd`.
- IFFT: when the active IFFT bit is 1, two multiplexers swap re and im of the
  unpacked input word (before the chain) and of the scaler output (before the
  packing). The bit changes only at a commit, when the chain is empty.

### 3.10.2 Frame counters

`in_cnt` and `out_cnt` count accepted beats modulo N of the active config
(`active_n_m1` = N - 1 from `c_fft_sizes`). `o_last` is `out_cnt = N - 1`.
The `i_last` check sets the sticky `framing_err`. See
[Interfaces, section 2.8](interfaces.md#28-frame-markers).

### 3.10.3 AXI4-Lite slave

`PROC_AXI_WR` sets `awready` and `wready` when `awvalid` and `wvalid` are
both high. In the next cycle the handshake completes (`wr_beat`), the
registers are written in `PROC_COMMIT` and `PROC_FRAME`, and `bvalid` (OKAY)
goes high after that edge. `PROC_AXI_RD` sets `arready` when `arvalid` is
high. At the address handshake it captures the read data and sets `rvalid`
after that edge. The two channels are independent. [Interfaces, section 2.4](interfaces.md#24-register-map) gives the
register map.

## 3.11 Final scaler (`mr_fft_scaler`)

The exit shifts of the stages divide the signal by 2^total_shift (sum of the
shifts of the scaling schedule). The DFT gain is N. The scaler
multiplies by `c = 2^total_shift / N`, so the output is X/N.

- `c` is a constant per config: `round(2^21 x 2^total_shift / N)`, s4.21
  (25 bits, the DSP A port). With the balanced schedule the values are
  between 1.053 and 1.896 (fixed schedule: 1.333 to 6.068).
- Pipeline: A (operand register), B (product plus half LSB, DSP M/P
  registers), C (truncate to s2.16). Latency 3 cycles. 2 DSP48E1.
- An output skid FIFO of depth 6 with a credit counter keeps `o_ready` a
  registered signal.

## 3.12 Latency constants

| Constant | Where | Value (`G_PIPELINE = true`) |
|---|---|---|
| `preadder_latency` | `mr_fft_pkg` | 3 (cap 1, 2), 0 in a cap 0 stage |
| `rotator_latency` | `mr_fft_pkg` | 5 |
| `C_TW_LAT` | `mr_fft_stage` | 6 with ROM style `block` (slots 0 to 7), 5 otherwise (slots 8, 9) |
| `C_CFG_SETTLE` | `mr_fft_stage` | 3 (gives 4 cycles of `o_ready = 0` after a config change or reset) |
| Scaler `C_LAT` | `mr_fft_scaler` | 3 |

If you change one of these latencies, also change the matching valid
pipeline, the alignment delay and the credit limits.

## 3.13 Coding rules in the RTL

- VHDL-2008, `ieee.fixed_pkg` for all arithmetic.
- Data registers have no reset. Valid bits, counters and credits have a
  synchronous reset. Some decode registers have no reset (`delay_last_r`, the
  "- 1" registers of `mr_fft_phase_delay_gen`, `radix_mask`, `s0`/`s1`). They
  get correct values from reset-defined sources during the 4-cycle settle
  window after reset.
- Elaboration functions calculate all tables. Do not write a table by hand.
- Two Vivado xsim 2022.2 workarounds are in the code. Keep them:
  1. The per-slot config table goes in as a generic
     (`G_CONFIGS => f_slot_configs(s)`), not as a deferred package constant.
  2. The preadder uses `shift_right` only with literal shift amounts
     (`f_exit_round`).
- `use_dsp` attributes mark the product registers in the preadder and the
  scaler. `rom_style` and `ram_style` attributes control the memory mapping.
