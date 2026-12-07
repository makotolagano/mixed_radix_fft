# 7. Implementation

## 7.1 Tools and target

| Item | Value |
|---|---|
| Synthesis and implementation | Vivado 2022.2 (the version of the PYNQ v3.0.1 image) |
| Device | Zynq-7000 XC7Z020-1CLG400 (PYNQ-Z2 board) |
| Language | VHDL-2008 (set `vhdl_version` to VHDL 2008 in the project) |
| Top for the block design | `mr_fft_top_wrap` |

## 7.2 Source files

Add these files to the Vivado project, in this order (packages first):

```
rtl/src/mr_fft_pkg.vhd
rtl/src/mr_fft_cfg_pkg.vhd
rtl/src/twiddle_pkg.vhd
rtl/src/twiddle_rom.vhd
rtl/src/fifo_fwft.vhd
rtl/src/mr_fft_fifo.vhd
rtl/src/mr_fft_preadder.vhd
rtl/src/mr_fft_rotator.vhd
rtl/src/mr_fft_phase_delay_gen.vhd
rtl/src/mr_fft_control.vhd
rtl/src/mr_fft_stage.vhd
rtl/src/mr_fft_scaler.vhd
rtl/src/mr_fft_chain.vhd
rtl/src/mr_fft_top.vhd
rtl/src/mr_fft_top_wrap.vhd
```

`scripts/filelist_vhdl.f` lists the same files. `scripts/create_project.tcl`
makes an RTL project from it:

```bash
vivado -mode batch -source scripts/create_project.tcl
```

The project goes to `scripts/vivado/` (part `xc7z020clg400-1`, top
`mr_fft_top_wrap`, simulation top `tb_mr_fft_top`). It adds
`scripts/mr_fft_top.xdc`, which constrains `i_clk` to 7.6 ns (`sys_clk`) for a
standalone run. In the PYNQ block design, the PS gives the clock and the XDC
file is not necessary.

## 7.3 Block design (PYNQ-Z2)

The bitstream in `hw/` comes from a block design with these IPs
(`hw/design_1_wrapper.hwh`):

| IP | Function |
|---|---|
| `processing_system7` | Zynq PS. FCLK_CLK0 = 100 MHz drives the full design. |
| `axi_dma` | 64-bit AXI4-Stream master and slave to and from the FFT. Memory-mapped side to the PS HP port (DDR). |
| `axi_interconnect` (x 3) | `ps7_0_axi_periph`: PS GP master to the FFT AXI4-Lite and the DMA registers. `axi_mem_intercon`, `axi_mem_intercon_1`: DMA to the PS HP port |
| `proc_sys_reset` | Active-low peripheral reset for the FFT IP and the DMA |
| `xlconstant` | Constant tie-off |
| `mr_fft_top_wrap` | The FFT IP |

Connections of the FFT IP:

| FFT port group | Connected to |
|---|---|
| `s_axi_*` | AXI interconnect from PS M_AXI_GP0. Base address `0x4000_0000` in `hw/mr_fft.ipynb`. |
| `i_sample`, `i_valid`, `i_last`, `o_ready` | DMA MM2S stream (TDATA, TVALID, TLAST, TREADY) |
| `o_sample`, `o_valid`, `o_last`, `i_ready` | DMA S2MM stream |
| `i_clk` | FCLK_CLK0 |
| reset | `rst_ps7_0_100M/peripheral_aresetn` (active low). The handoff file names this IP port `i_reset`. The current `mr_fft_top_wrap.vhd` names it `i_reset_n`. |

> **NOTE:** The reports, the bitstream and the handoff file in `hw/` come from
> the source before the changes of 2026-12-07: the fixes of
> [Known limitations, section 8.6](limitations.md#86-fixed-items) and the PPA
> optimizations of [PPA optimization study](ppa_optimizations.md) (grouped
> twiddle ROM, 3-multiplier rotator, single preadder bias, LUTRAM FIFOs,
> control decode, radix-2² pairs, balanced scaling). The DSP count of the
> current source is 53 (computed, table below); the other numbers below are
> the old ones. Run Vivado again to get the numbers of the current source.

## 7.4 Resource utilization

Placed design, `hw/mr_fft_top_utilization_placed.rpt` (design `mr_fft_top`):

| Resource | Used | Available | Utilization |
|---|---:|---:|---:|
| Slice LUTs | 17538 | 53200 | 33.0 % |
| LUT as logic | 15774 | 53200 | 29.7 % |
| LUT as distributed RAM | 1536 | 17400 | 8.8 % |
| LUT as shift register | 228 | 17400 | 1.3 % |
| Slice registers | 12780 | 106400 | 12.0 % |
| Block RAM tiles | 34 | 140 | 24.3 % |
| RAMB36E1 | 29 | 140 | 20.7 % |
| RAMB18E1 | 10 | 280 | 3.6 % |
| DSP48E1 | 72 | 220 | 32.7 % |

### DSP48E1 breakdown

| Block | Count | DSP each | Total |
|---|---:|---:|---:|
| Rotators, 3-multiplier form (slots 1, 3, 5 to 9; slots 0, 2, 4 are radix-2² pair-first, slot 10 has delay 1) | 7 | 3 | 21 |
| Radix-2/3/5 preadders (k6/k2, k3, k4, k5) | 3 | 8 | 24 |
| Radix-2/3 preadders (k6) | 3 | 2 | 6 |
| Final scaler | 1 | 2 | 2 |
| **Total (current source)** | | | **53** |

The `hw/` report has 72: the old design had 10 rotators with 4 DSPs each.

The radix-2 preadders have no multiplier.

### Memory

- Delay and result FIFOs of 128 words or more use block RAM (slots 0 to 3
  and slot 5, `fifo_fwft`). The smaller FIFOs use distributed RAM
  (`fifo_lut`).
- The twiddle ROMs of slots 1, 3, 5, 6 and 7 use block RAM
  (`rom_style = "block"`); slots 0, 2 and 4 have no ROM (radix-2² pair-first).
  Slot 1 stores 4345 words of 36 bits (the old slot 0 stored 7189 in the
  `hw/` build). The ROMs of slots 8 and 9 use the `auto` style (LUTs).
- The twiddle ROMs use more block RAM than the FIFOs. The current source
  needs 7385 ROM words instead of 18683 (grouped tables and radix-2² pairs).

[Architecture, section 3.3.4](architecture.md#334-per-slot-parameters) lists
the FIFO depths and ROM sizes per slot.

### Block RAM estimate (model of the Vivado mapping)

Word counts alone do not give the block RAM count, because Vivado maps
memories in fixed primitive shapes and does not handle depths that are not
a power of two optimally. `scripts/bram_estimate.py` models the default
mapping of Vivado on 7-series:

| # | Rule | Source |
|---|---|---|
| 1 | The depth D is rounded up to the next power of two P. Example: 40K x 36 is mapped as 64K deep and uses 72 block RAMs by default; a manual split into 32K + 8K needs 40. | [UG906, "Optimizing RAMB Utilization when Memory Depth is not a Power of 2"](https://docs.amd.com/r/2024.1-English/ug906-vivado-design-analysis/Optimizing-RAMB-Utilization-when-Memory-Depth-is-not-a-Power-of-2) |
| 2 | A memory that needs several primitives is split side by side over the width, with one primitive shape that covers the depth P (no address decode over the depth). For example 2K x 36 = two 2K x 18. Stacking over the depth needs `RAM_DECOMP = "power"`. | [UG901, RAM_DECOMP](https://docs.amd.com/r/en-US/ug901-vivado-synthesis/RAM_DECOMP), [UG906, deep memory decomposition](https://docs.amd.com/r/en-US/ug906-vivado-design-analysis/Decomposing-Deep-Memory-Configurations-for-Balanced-Power-and-Performance) |
| 3 | RAMB36E1 shapes: 32K x 1, 16K x 2, 8K x 4, 4K x 9, 2K x 18, 1K x 36 (true dual port), 512 x 72 (simple dual port); two RAMB36 cascade to 64K x 1. RAMB18E1: 16K x 1 to 1K x 18, 512 x 36 (simple dual port). | [UG953, RAMB36E1](https://docs.amd.com/r/en-US/ug953-vivado-7series-libraries/RAMB36E1), [UG953, RAMB18E1](https://docs.amd.com/r/en-US/ug953-vivado-7series-libraries/RAMB18E1) |
| 4 | A memory that fits one RAMB18 shape (P x 36 <= 18 Kb, so P <= 512) uses one RAMB18; else RAMB36 primitives. | Calibration (below) |
| 5 | `distributed` never uses block RAM. An `auto` ROM went to block RAM at 337 x 36 and to LUTs at 104 x 36 in the old build; the model uses 8192 bits as the limit. | Calibration (below) |

**Calibration.** For the memories of the `hw/` build (source of the first
commit), the model gives exactly 29 RAMB36 + 10 RAMB18 = 34 tiles, the
numbers of `hw/mr_fft_top_utilization_placed.rpt`. A model without the
power-of-two rounding (depth stacking in 1K x 36) gives 21 RAMB36 + 11
RAMB18 and does not agree with the report. The script stops if the
calibration fails.

**Estimate per step** (tiles = RAMB36 + RAMB18 / 2):

| Design | Twiddle ROMs | FIFOs | Total |
|---|---:|---:|---:|
| `hw/` build (one table per config entry) | 26 + 3 x 0.5 = 27.5 | 3 + 7 x 0.5 = 6.5 | **34** (equals the report) |
| Grouped tables (PPA patch 01) | 17 + 4 x 0.5 = 19 | 6.5 | 25.5 |
| Grouped tables + radix-2² | 13 + 2 x 0.5 = 14 | 6.5 | 20.5 |
| Grouped tables + radix-2² + power-of-two ROM split (**current RTL**) | 6 + 5 x 0.5 = 8.5 | 6.5 | **15** |

Main memories of the current RTL:

| Memory | Depth | P | Mapping |
|---|---:|---:|---|
| Slot 0 delay FIFO | 1620 | 2048 | 2 x RAMB36 (2K x 18) |
| Slot 1 delay FIFO | 810 | 1024 | 1 x RAMB36 (1K x 36) |
| Slot 1 twiddle ROM, low / high part | 4096 / 249 | 4096 / 256 | 4 x RAMB36 (4K x 9) + 1 x RAMB18 |
| Slot 3 twiddle ROM, low / high part | 1024 / 205 | 1024 / 256 | 1 x RAMB36 (1K x 36) + 1 x RAMB18 |
| Slot 5 twiddle ROM, low / high part | 1024 / 246 | 1024 / 256 | 1 x RAMB36 (1K x 36) + 1 x RAMB18 |
| Slots 2, 3, 5 FIFOs (384, 405, 2 x 243, 3 x 248), slot 6 and 7 ROMs (323, 111) | <= 512 | <= 512 | 1 x RAMB18 each (9 in total) |

**Power-of-two ROM split.** Without the split, the slot-1 ROM (4345 words,
only 249 more than 4096) would be rounded to 8192 deep and use 9 RAMB36.
`twiddle_rom` therefore stores a block ROM whose depth is not a power of two
as a 2^k part and the rest, when that needs fewer block RAMs (`f_split`,
with the same cost rule as the model). This is the fix that UG906 suggests.
It applies to slots 1, 3 and 5 and saves 5.5 tiles (20.5 -> 15).

Run the model (`--nosplit` also shows the result without the split):

```bash
.venv/bin/python scripts/bram_estimate.py --nosplit
```

## 7.5 Timing

`hw/mr_fft_top_timing_summary_routed.rpt` (design `mr_fft_top`):

| Item | Value |
|---|---|
| Clock constraint (`sys_clk`) | 7.6 ns (131.6 MHz) |
| Worst negative slack (setup) | +0.043 ns |
| Worst hold slack | +0.038 ns |
| Failing endpoints | 0 |

This result is for `mr_fft_top` with a 7.6 ns clock constraint. The PYNQ
block design in `hw/` runs the IP at 100 MHz (FCLK_CLK0). At 131.6 MHz and
one sample per clock, the throughput is 131.6 Msample/s.

## 7.6 Board files and flow

| File | Description |
|---|---|
| `hw/design_1_wrapper.bit` | Bitstream for the PYNQ-Z2 |
| `hw/design_1_wrapper.hwh` | Hardware handoff for the PYNQ `Overlay` class |
| `hw/mr_fft.ipynb` | Jupyter notebook for the board: load the overlay, configure the IP, DMA transfer, analysis |
| `model/pynq_fft_test.py` | Helper functions for the notebook (copy to the board) |
| `pynq_fft_test_demo.png` | Example output plot |

**To run a transform on the board:**

1. Copy `design_1_wrapper.bit`, `design_1_wrapper.hwh`, `mr_fft.ipynb` and
   `model/pynq_fft_test.py` to one folder on the board. The `.bit` and `.hwh`
   files must have the same base name.
2. Open `mr_fft.ipynb` in the board Jupyter server.
3. Load the overlay: `Overlay("./design_1_wrapper.bit")`.
4. Configure the size: write `CONFIG_SEL`, write `CTRL.COMMIT`, read
   `STATUS` until `BUSY = 0`
   ([Interfaces, section 2.9](interfaces.md#29-programming-sequence)).
5. Fill an input buffer with `pack(x)` (N beats of `uint64`).
6. Start the receive transfer and the send transfer on the DMA. Wait for both.
7. Analyze with `analyze(x, output_buffer, n)`. It reorders the output and
   prints the SQNR against `np.fft.fft(x) / n`.

## 7.7 Synthesizability check without Vivado

GHDL can check that the RTL is synthesizable:

```bash
make -C scripts synth          # one stage (mr_fft_stage_synth, default slot 8)
make -C scripts synth-chain    # the full chain
```
