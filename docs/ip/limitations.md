# 8. Known limitations

This list comes from a review of the RTL, the model, the scripts and the
thesis on 2026-12-07. Section 8.6 lists the items that were fixed after the
review.

## 8.1 Functional limitations

| # | Limitation | Location | Workaround or action |
|---|---|---|---|
| F2 | The output is in digit-reversed order. There is no reorder unit. | `mr_fft_chain.vhd` | Reorder in software. The thesis (chapter "Future Work") describes a ping-pong buffer with a digit-inversion LUT (about 9 BRAM tiles for N = 3240). |
| F3 | A COMMIT with a partial frame in the IP does not end. | `mr_fft_top.vhd` (`PROC_COMMIT`) | Send only whole frames. To recover, write `CTRL.CANCEL` (`0x8`), complete the frame and commit again. A flush command would remove the partial frame. |
| F4 | `i_last` is only checked. The IP does not resynchronize its frame counters on `i_last`. | `mr_fft_top.vhd` (`PROC_FRAME`) | Make sure that the source framing is correct. Monitor `STATUS.FRAMING_ERR`. |
| F5 | Overflow wraps. There is no saturation and no overflow flag. | `mr_fft_pkg.vhd` (`fixed_wrap`) | Keep the input peak at about 0.9 full scale or lower. |
| F6 | Only `G_PIPELINE = true` is verified and implemented. | `mr_fft_top.vhd` | Simulate the `false` build before you use it. |

## 8.2 Robustness items

| # | Item | Location | Possible action |
|---|---|---|---|
| R3 | `s_axi_wstrb` is not used. `bresp` and `rresp` are always OKAY, also for an unknown address. | `mr_fft_top.vhd` | Return SLVERR for unknown addresses if the system needs it. Note: on Zynq, a SLVERR on a CPU access causes a data abort. |
| R6 | Applies to the block RAM FIFOs only (`fifo_lut` has no gap); the radix-2 delay FIFOs of slots 0 to 3 are block RAM FIFOs. `fifo_fwft` can show `o_rd_valid = 0` for 1 cycle while it holds a word (a word that goes through the memory needs 2 cycles to reach the head). The stages pop the delay FIFOs without a check of `o_rd_valid`. The radix-2/3 and radix-2/3/5 stages never write and pop a delay FIFO in the same phase, so they are not affected. The radix-2 stage writes and pops its FIFO at the same time (X1 write-back, and the next fill during the X1 drain). A simulation assertion in the stage (`PROC_POP_CHECK`) reports a pop with no valid head. It did not fire in the regression (random gaps on both sides), and the board test passes, but no analysis proves that the radix-2 stage never pops during such a gap. | `mr_fft_stage.vhd` (`GEN_FLOW_RADIX2`), `fifo_fwft.vhd` | Run a long random stress test of the radix-2 stage. Or let `fifo_fwft` write into `mid` when `rd_q` moves to `head` in the same cycle, which removes the gap. |

## 8.3 Area items

| # | Item | Location | Possible action |
|---|---|---|---|
| A2 | The twiddle ROMs use more block RAM than the FIFOs. With the grouped tables, slots 0 and 1 still store 4345 and 2528 words. | `twiddle_pkg.vhd` | See the thesis section "Reduction of Twiddle Storage" (for example one shared table for all sizes with a common divisor). |

## 8.4 Repository and flow items

| # | Item | Location | Action |
|---|---|---|---|
| S12 | The handoff file `hw/design_1_wrapper.hwh` names the IP reset port `i_reset`. The current `mr_fft_top_wrap.vhd` names it `i_reset_n`. The bitstream can come from an older version of the source. It does not contain the fixes of section 8.6. | `hw/` | Rebuild the bitstream from the current source (Vivado 2022.2, see [Implementation](implementation.md)) and update the reports. |
| S13 | The `ID` register still reads `0x0FF70100`, but the `CTRL` behavior and the numerical results changed (section 8.6). | `mr_fft_top.vhd` (`C_ID`) | Change `C_ID` if software must tell the two versions apart. |

## 8.5 Differences between the thesis and the RTL

| # | Thesis | RTL |
|---|---|---|
| T1 | Table "Buffer storage of the eleven slots": 2 result FIFOs per radix-2/3 slot and 4 per radix-2/3/5 slot. | `mr_fft_stage.vhd` instantiates `C_MAX_RADIX` result FIFOs: 3 per radix-2/3 slot and 5 per radix-2/3/5 slot. |
| T2 | The IFFT is described as a software method. | The top now has a hardware IFFT mode (`CTRL.IFFT`, swap method). |
| T3 | Twiddle ROM sizes. | Grouped tables, and no ROM in slots 0, 2, 4 (radix-2²). |
| T4 | Fixed scaling schedule, SQNR 77 to 43 dB. | Balanced schedule by default (`c_balanced_scaling`), SQNR 78 to 52 dB. |
| T5 | Slot placement: 2s in consecutive slots. | Radix-2² placement (`c_use_r22`): an odd number of 2s below 6 skips the first slot of the last pair. |
| T6 | 72 DSP48E1. | 53 (3-multiplier rotators, 7 rotators instead of 10). |

The thesis is a submitted document, so it was not changed.

## 8.6 Fixed items

These items were open in the first review and are now fixed. The full
regression passes with the fixes ([Verification](verification.md#64-results)).

| # | Item | Fix |
|---|---|---|
| F1 | `CTRL.IFFT` had no effect on the datapath. | The top swaps re/im at the chain input and the scaler output when the active IFFT bit is 1. `tb_mr_fft_top` checks all its sizes in IFFT mode. |
| R1 | `CONFIG_SEL` values 53 to 63 reached the twiddle ROM tables without a clamp. | The top clamps `CONFIG_SEL` at the write (values above 52 store 52), and `twiddle_rom` clamps its select. |
| R2 | A `CTRL` write with bit 0 = 0 cancelled a pending commit (for example `CLR_FERR`). | Bit 0 = 0 has no effect. New bit 3 `CANCEL` clears a pending commit. The IFFT bit is taken only with `COMMIT`. |
| R4 | `fifo_fwft` dropped a write to a full memory without a message. | Simulation assertion `PROC_OVERFLOW_CHECK`. |
| R5 | `bvalid` and `rvalid` came in the same cycle as the address handshake (AXI violation). | The responses come one cycle after the handshake. |
| A1 | Each twiddle ROM stored one block per config entry, also for repeated N and bypass entries. | One block per distinct N. Total ROM words in slots 0 to 9: 18683 before, 16681 after (slot 5: 2784 to 1629). |
| S1 | `filelist_vhdl.f` did not contain `mr_fft_scaler.vhd` and `mr_fft_top_wrap.vhd`. | Added. |
| S2 | `create_project.tcl` targeted `xc7a200tsbg484-1` with `full_adder` as top. | Now `xc7z020clg400-1`, top `mr_fft_top_wrap`, simulation top `tb_mr_fft_top`, VHDL-2008 file type, XDC and vector file added. |
| S3 | `tb_mr_fft_top` needed `--max-stack-alloc=0` on the command line. | Default `RUN_FLAGS` in `scripts/Makefile`. |
| S4 | `tb_mr_fft_preadder_gen` was not in the Makefile. | In `sim-all`. New targets `vectors`; `sim-all` makes the CSV when it is missing. |
| S5 | The defaults of `twiddle_rom_ref.py` did not give the checked-in vectors. | Defaults are now `--frac 16` and the 8 configs of the package. |
| S6 | `tb_mr_fft_top` had its random gaps disabled. | Random gaps on both sides are enabled. N = 1536 and 3240 are added to the vectors (full delay FIFO depth in slots 0 to 3). |
| S7, S8 | Comments referred to missing documents and to old stage ports. | Comments point to `docs/ip/` and describe `i_config_sel`. |
| S9 | `utils.Fifo_fxp` used `Fxp` without an import. | Import added. |
| S10 | Unused files in `rtl/src` and `rtl/tb`. | Moved to `rtl/legacy/`. New `tb_fifo_fwft` tests the FIFO that the IP uses. |
| S11 | No XDC file. | `scripts/mr_fft_top.xdc` (7.6 ns, `sys_clk`) for standalone runs. |
| A1+ | Twiddle ROMs stored one table per size. | Grouped master tables (10319 words instead of 16658), see [PPA optimization study](ppa_optimizations.md). |
| X1 | Every radix-2 stage had a twiddle ROM and a rotator. | Radix-2² pairs on slots (0,1), (2,3), (4,5): slots 0, 2, 4 multiply by -j only. DSP 62 -> 53. |
| X2 | Fixed scaling schedule. | Balanced schedule: worst-case SQNR 42.9 -> 52.0 dB. |
| - | The tone of `pynq_fft_test.make_signal` had a component peak of 1.41. | Peak 0.9 (input contract). The `test_sqnr_plot.py` comment now states the real amplitude. |
