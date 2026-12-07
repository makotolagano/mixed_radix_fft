# PPA prototype patches

These patches are the prototypes of [PPA optimization study](../ppa_optimizations.md),
section 9.2. They are not applied to the RTL. The patches are a stack: apply
them in the order 01, 02, 03, 04 on the commit that added this folder. Each
patch is relative to the result of the patches before it.

| Patch | Contents | Files |
|---|---|---|
| `01_twiddle_grouped_rom.diff` | Grouped (stride) twiddle tables, octant form only | `twiddle_pkg.vhd`, `twiddle_rom.vhd`, `mr_fft_stage.vhd` |
| `02_gauss_rotator_preadder_bias.diff` | 3-multiplier rotator with DSP rounding, single exit bias, DSP pre-adders | `mr_fft_rotator.vhd`, `mr_fft_preadder.vhd` |
| `03_control_demux_phase_decode.diff` | No demux zeroing, registered phase decode, delay - 1 table | `mr_fft_stage.vhd`, `mr_fft_phase_delay_gen.vhd` |
| `04_lut_fifo.diff` | `fifo_lut` for distributed FIFOs | new `fifo_lut.vhd`, `mr_fft_fifo.vhd`, `mr_fft_stage.vhd`, `scripts/Makefile` |

## Verification status (2026-12-07, GHDL 6.0.0)

- Each prototype alone (on the base commit): `make -C scripts sim-all`
  passes (7 testbenches).
- The full stack 01 to 04: `make -C scripts sim-all` passes, and
  `make -C scripts synth-chain` passes. `git apply` of the stack gives a tree
  identical to the verified one.
- No Vivado run.

## How to apply

1. Go to the repository root.
2. Apply the patches in order:

   ```bash
   for p in docs/ip/ppa_patches/0*.diff; do git apply "$p"; done
   ```

3. Run the regression:

   ```bash
   make -C scripts sim-all
   ```

Patches 01, 03 and 04 all change `mr_fft_stage.vhd`, so a later patch does
not apply without the earlier ones. To take only some of them, apply the
patches up to the last one that you need, or merge by hand.
