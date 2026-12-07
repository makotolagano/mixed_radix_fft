# 6. Verification

## 6.1 Strategy

The verification is bottom-up and uses self-checking testbenches. The Python
fixed-point model ([Python model](python_model.md)) gives all expected values
as integer codes. Each testbench compares the raw two's-complement codes beat
by beat. A PASS thus proves that the RTL is bit-exact with the model for the
tested stimulus. The model SQNR results then apply to the RTL.

```mermaid
flowchart LR
    M["model/mixed_radix_fft_fxp.py"] --> G1["twiddle_rom_ref.py"] --> V1["twiddle_vectors_pkg.vhd"] --> T1["tb_twiddle_rom_gen"]
    M --> G2["preadder_ref.py"] --> V2["preadder_vectors_pkg.vhd"] --> T2["tb_mr_fft_preadder_gen"]
    M --> G3["stage_ref.py --cap 2/1/0"] --> V3["stage_vectors*_pkg.vhd"] --> T3["tb_mr_fft_stage*"]
    M --> G4["chain_ref.py"] --> V4["chain_vectors.csv<br/>(read at run time)"] --> T4["tb_mr_fft_top"]
```

Simulator: GHDL (VHDL-2008). Vivado xsim 2022.2 cannot simulate the full
chain: its debug database fails on the large elaboration-time constants.

## 6.2 Testbenches

| Testbench | DUT | Checks | Stimulus |
|---|---|---|---|
| `tb_fifo_fwft` | `fifo_fwft` or `fifo_lut` (generic `G_IMPL` = `fwft`, `lut`, `lut_async`; `G_DEPTH`, default 5) | Order and data against a reference queue, no lost or repeated word, `o_full` only with `G_DEPTH` words in memory, occupancy <= capacity (`G_DEPTH` + 3, + 1, + 0), a stored word visible within 2 cycles (`fwft`) or at once (`fifo_lut`) | 20000 cycles, random writes (only while `o_full = 0`) and pops, 4 duty-cycle patterns |
| `tb_twiddle_rom_gen` | `twiddle_rom`, `REGISTERED = true`, `G_OUTPUT_REG = false` | 120 (config, k) pairs against the golden codes, 8 configs, all three reduction levels | Golden package |
| `tb_mr_fft_preadder_gen` | `mr_fft_preadder`, capabilities 2, 1, 0, combinational | 306 vectors, all radix modes of each capability, corner codes (0, ±1, max, min, alternate bits) and random codes | Golden package |
| `tb_mr_fft_stage` | `mr_fft_stage`, capability 2, configs (2,8) (2,2) (5,20) (2,4) (3,12) (5,5) and bypass | Bit-exact output per config, conservation (outputs = inputs after drain), bypass pass-through, reconfiguration without reset in mixed order | Random valid and ready gaps on both sides, junk data when not valid |
| `tb_mr_fft_stage_cap1` | `mr_fft_stage`, capability 1, configs (2,8) (3,3) (3,12) (2,4) (3,6) (2,2) and bypass | Same as above | Same as above |
| `tb_mr_fft_stage_cap0` | `mr_fft_stage`, capability 0, configs (2,8) (2,2) (2,4) and bypass | Same as above | Same as above |
| `tb_mr_fft_top` | `mr_fft_top`, `G_PIPELINE = true`, full 11-slot chain and scaler | See the list below | N = 12, 24, 48, 60, 96, 120, 192, 300, 1536, 2916, 3240 (every radix-2² placement case), each in FFT and IFFT mode, sizes changed on the fly (one reset), 2 data frames + 1 flush frame each, random valid and ready gaps |

`tb_mr_fft_top` checks:

1. `ID` and the reset value of `STATUS`.
2. For each size and direction: configuration over AXI4-Lite, `FFT_SIZE` and
   `STATUS.IFFT` readback, bit-exact output (IFFT mode: swapped input must
   give swapped expected codes), `o_last` on every N-th output beat,
   `IN_FLIGHT = 0` after the drain, no `FRAMING_ERR`.
3. A `CONFIG_SEL` write does not change `CONFIG_ACTIVE` before a commit.
4. A misplaced `i_last` sets `FRAMING_ERR`. `CTRL.CLR_FERR` clears it.
5. `CANCEL`: a commit with half a frame in the chain keeps `BUSY = 1`. A
   `CTRL` write without `COMMIT` (`CLR_FERR`) does not cancel it. `CANCEL`
   clears `BUSY`. The completed frame then matches the model.
6. A `CONFIG_SEL` write of 200 reads back as 52. A commit of 63 gives
   N = 3240 in `FFT_SIZE` and 52 in `CONFIG_ACTIVE`.

Old testbenches that are not in the regression are in `rtl/legacy/`.

## 6.3 How to run

Requirements: GHDL with VHDL-2008 support (tested with GHDL 6.0.0), Python
with the packages of [Python model, section 5.1](python_model.md#51-installation),
GTKWave for waveforms (optional).

**To run the regression:**

1. Go to the repository root.
2. Run all testbenches:

   ```bash
   make -C scripts sim-all
   ```

3. Look for one `TB PASS` line per testbench. A failure stops `sim-all`.

`sim-all` makes `rtl/tb/chain_vectors.csv` with `model/chain_ref.py` if the
file does not exist. After a model change, run `make -C scripts vectors` to
regenerate all golden vectors.

### Makefile targets (`scripts/Makefile`)

| Target | Action |
|---|---|
| `analyze` | Analyze all design and testbench files into `outputs/ghdl` |
| `sim TB=<name>` | Run one testbench (default `tb_mr_fft_stage`) |
| `sim-all` | Run `tb_fifo_fwft` (all three `G_IMPL` values), `tb_twiddle_rom_gen`, `tb_mr_fft_preadder_gen`, `tb_mr_fft_stage`, `tb_mr_fft_stage_cap1`, `tb_mr_fft_stage_cap0`, `tb_mr_fft_top` |
| `vectors` | Regenerate all golden vectors from the Python model |
| `wave TB=<name>` | Run one testbench and write `outputs/ghdl/<name>.ghw` for GTKWave |
| `synth` | `ghdl synth` of `mr_fft_stage_synth` (synthesizability check) |
| `synth-chain` | `ghdl synth` of `mr_fft_chain` |
| `clean` | Remove `outputs/ghdl` |

Useful variables:

| Variable | Default | Use |
|---|---|---|
| `TB` | `tb_mr_fft_stage` | Testbench for `sim` and `wave` |
| `RUN_FLAGS` | `--ieee-asserts=disable --max-stack-alloc=0` | GHDL run options. `tb_mr_fft_top` needs `--max-stack-alloc=0` (a 252 kB local array). |
| `WORKDIR` | `outputs/ghdl` | GHDL work folder |
| `PYTHON` | `.venv/bin/python` | Python for the vector generators |
| `GHDL` | `ghdl` | GHDL executable |

`tb_mr_fft_top` looks for `rtl/tb/chain_vectors.csv` relative to the current
folder, `../` and `../../`. To use another file, run it alone and add
`-gG_VEC_FILE=<path>` to `RUN_FLAGS`. `tb_fifo_fwft` accepts
`-gG_IMPL=<fwft|lut|lut_async>`, `-gG_DEPTH=<n>` and `-gG_CYCLES=<n>`.

## 6.4 Results

Regression run on 2026-12-07 with `make -C scripts sim-all`, GHDL 6.0.0,
macOS (arm64):

| Testbench | Result |
|---|---|
| `tb_fifo_fwft` | PASS for `fwft`, `lut` and `lut_async` at depth 5 (also run with depths 1, 2, 16: PASS) |
| `tb_twiddle_rom_gen` | PASS, 120 vectors |
| `tb_mr_fft_preadder_gen` | PASS, 306 vectors |
| `tb_mr_fft_stage` | PASS, 6 configs + bypass segments |
| `tb_mr_fft_stage_cap1` | PASS, 6 configs + bypass segments |
| `tb_mr_fft_stage_cap0` | PASS, 3 configs + bypass segments |
| `tb_mr_fft_top` | PASS, 11 sizes x 2 directions, 34176 output samples bit-exact, framing, cancel and clamp tests |

`make -C scripts synth` and `make -C scripts synth-chain` also pass.

Negative checks (2026-12-07): the new RTL fails `tb_mr_fft_top` with
vectors of the fixed schedule (from N = 60 on) and with vectors without
radix-2² (all sizes). The testbench thus checks both features. The
generators reproduce the checked-in vector packages exactly.

The thesis reports a board test on the PYNQ-Z2: the core output was bit-exact
with the model for every supported size (forward FFT, with the bitstream in
`hw/`).

## 6.5 Coverage gaps

These items are not verified in simulation. They are the first candidates for
new tests.

| # | Gap | Risk |
|---|---|---|
| 1 | `tb_mr_fft_top` uses 11 of the 53 sizes. | The placement, the shifts, the radix-2² modes and the scaler codes of all 53 sizes are checked against the model at elaboration level (583 slot entries, 53 codes), but the datapath of the other 42 sizes is not simulated. The board test covered the older design only. |
| 2 | `G_PIPELINE = false` is not simulated at stage or top level. | The combinational build can have different latency or credit behavior. |
| 3 | No stress test of the radix-2 stage for the `fifo_fwft` valid gap (see [Known limitations](limitations.md), R6). | A delay FIFO pop during a 1-cycle valid gap would use a wrong word. |
| 4 | `twiddle_rom` with `G_OUTPUT_REG = true` is not unit tested. | Covered only through `tb_mr_fft_top` (slots 0 to 7 use the `block` style). |
| 5 | No test for full-scale or overflow input. | The wrap overflow behavior of the chain is not characterized. |
| 6 | No AXI4-Lite test with `awvalid` and `wvalid` at different times, or with `bready`/`rready` held low. No formal protocol check. | Protocol corner cases |

## 6.6 How to add a test

1. If the expected values change, change the model, then the generator.
   Do not edit a generated vector file by hand.
2. Reuse the procedures of `tb_mr_fft_top.vhd`: `axi_write`, `axi_read`,
   `configure` (with the `ifft` argument), the `vec_*` readers and the
   `lcg()` random function.
3. Drive the inputs after the rising edge. Sample the outputs at the falling
   edge. If the stimulus depends on a DUT output, wait a short time after the
   edge before you read it (see `tb_fifo_fwft`).
4. Add a guard counter to each wait loop, so a deadlock fails the test.
5. Print one PASS or FAIL line per case and one final `TB PASS` line.
6. Add the file to `TB_SRCS` and the name to `ALL_TBS` in
   `scripts/Makefile`.
7. Update the tables in this document.
