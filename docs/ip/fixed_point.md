# 4. Fixed-point design

The RTL and the Python model use the same fixed-point rules. The model is the
reference: each RTL result is bit-exact with it. The convention is
"18 bits in memory, wide in flight": all stored and streamed words are s2.16,
and the arithmetic inside a block is wider. Each block rounds once, at its
exit.

## 4.1 Number formats

`sI.F` = signed, I integer bits (sign included), F fraction bits.

| Name in `mr_fft_pkg` | Format | Bits | Use |
|---|---|---:|---|
| `t_cmplx` (`c_fxp_int_width`, `c_fxp_frac_width`) | s2.16 | 18 | Stream words, FIFO words, stage inputs and outputs |
| `t_cmplx_wide` (`c_fxp_int_wide_width`, `c_fxp_frac_wide_width`) | s5.18 | 23 | Preadder adder tree. Exact for any s2.16 input. |
| `t_cmplx_prod` (`c_fxp_prod_int_width`, `c_fxp_prod_frac_width`) | s6.22 | 28 | Coefficient products after the trim, t3 adds |
| `t_acc` (in the preadder) | s7.22 | 29 | Output sums, one growth bit |
| `t_cmplx_coeff` (`c_coeff_int_width`, `c_coeff_frac_width`) | s2.16 | 18 | Butterfly constants k2 to k6 |
| `t_cmplx_twiddle` (`c_twiddle_int_width`, `c_twiddle_frac_width`) | s2.16 | 18 | Twiddle factors |
| Rotator products | s4.32 / s5.32 | 36 / 37 | Full precision before the rounding |
| Scaler constant (`c_scale_int`, `c_scale_frac`) | s4.21 | 25 | Final scaler code (DSP A port) |

The 18-bit data word fits the DSP48E1 B port. The 25-bit scaler constant fits
the A port. A 36-bit complex word fits one 36-bit BRAM word.

The package constant `c_guard_bits = 3` is not used by the RTL.

## 4.2 Rounding and overflow

- **Rounding: half-up.** Add half an LSB of the target format, then truncate
  (`resize(x + half, ..., fixed_wrap, fixed_truncate)`). Ties go toward +∞.
  The DSP post-adder or a carry-in adds the half LSB, so the rounding costs
  no extra logic. The model calls this mode `'half_up'`.
- **Overflow: wrap.** No saturation in the datapath. The input contract
  (peak at about 0.9 full scale) and the scaling schedule keep the values in
  range.
- **Twiddle and butterfly constants:** rounded to nearest at elaboration
  (`math_real.round`, ties away from 0). Constants k2 to k6 use
  `to_sfixed(..., fixed_wrap, c_fxp_round)`.
- `c_fxp_round` (`fixed_round`) is also used in the s5.18 add, subtract and
  widen operators of `mr_fft_pkg`. These operations are exact, so the
  rounding mode has no effect there.

## 4.3 Where rounding occurs

| Block | Rounding points | Result |
|---|---|---|
| Preadder | 1. Coefficient products: raw product + 2^-23, truncate to 22 fraction bits. 2. Exit: + half LSB of the shifted result, shift right by 1/2/3, truncate to s2.16. The exit bias is added once to x0 (exact, because every output contains x0 once). | s2.16 |
| Rotator | Full-precision product sum + 2^-17, truncate to s2.16 (3-multiplier form, bias in the DSP) | s2.16 |
| Scaler | Product + 2^-17, truncate to s2.16 | s2.16 |
| Twiddle ROM | None at run time (exact folds) | s2.16 |

The adds in s5.18 and s6.22 are exact. The capability 0 and 1 butterflies use
the same adder and rounding sequence as the radix-2 and radix-3 paths of the
capability 2 butterfly. So a size gives the same result in any slot.

## 4.4 Scaling schedule

Each stage divides its butterfly output by 2^s (the exit shift). The shift is
part of the preadder exit rounding (`f_exit_round`); the stage gives it to
the preadder through the `i_shift` port. Two schedules exist; the package
constant `c_balanced_scaling` (default `true`) selects one, and
`DEFAULT_SCALING` in `model/mr_fft_ip.py` must agree with it.

**Balanced schedule (default).** Along the active radices in chain order,
each stage takes the smallest candidate shift that keeps the cumulative gain
prod(r) / prod(2^s) at or below 1:

| Radix | Candidate shifts | Rule |
|---:|---|---|
| 2 | 1 | always 1 (gain exactly 1) |
| 3 | 1 or 2 | 1 if prod(r) x 3 <= prod(2^s) x 2, else 2 |
| 5 | 2 or 3 | 2 if prod(r) x 5 <= prod(2^s) x 4, else 3 |

Because the cumulative gain never exceeds 1, a stage output can never be
larger than the input range (the same guarantee as the fixed schedule), but
the signal stays closer to full scale. Example N = 3240 (2 2 2 3 3 3 3 5):
shifts 1 1 1 2 2 1 2 2 (total 12) instead of 1 1 1 2 2 2 2 3 (total 14).
`f_shift_placement` in `mr_fft_pkg.vhd` and `shift_schedule()` in
`model/mr_fft_ip.py` implement the same integer rule; the shifts of every
size are in [Interfaces, section 2.5](interfaces.md#25-configuration-table).

**Fixed schedule.** s = ceil(log2(r)): 1 for radix-2, 2 for radix-3, 3 for
radix-5. A radix-3 or radix-5 stage then loses 2.5 dB or 4.1 dB of signal
level, and the final scaler amplifies the rounding noise of the later
stages by the same amount.

## 4.5 Final scaler

After the chain, the signal is `DFT(x) x 2^-total_shift`, where
`total_shift` is the sum of the exit shifts. The scaler multiplies by
`c = 2^total_shift / N`:

```
code(N) = round(2^21 x 2^total_shift / N)          (f_fft_scales)
```

The final result is `DFT(x) / N`. N always has a factor 3, so
`2^total_shift / N` is never a half code and the rounding has no ties. With
the balanced schedule, c is between 1.053 and 1.896 (fixed schedule: 1.333 to
6.068). The model class `MixedRadix_FinalScaler_FXP(quantized_scale_frac=21)`
uses the same quantized constant.

## 4.6 Accuracy

SQNR of the fixed-point chain against a float64 FFT / N, half-up rounding,
from the model (the RTL is bit-exact with it). Stimulus: complex white
Gaussian noise, sigma = 0.225 per component (4 sigma peak at 0.9, clipped
there), 16 frames per size, all 53 sizes (`model/sqnr_ip.py`):

| Variant | N = 12 | N = 60 | N = 300 | N = 1536 | N = 2916 | N = 3072 | N = 3240 | Min | Mean |
|---|---:|---:|---:|---:|---:|---:|---:|---|---:|
| Balanced + radix-2², s2.16 (**current RTL**) | 78.0 | 71.7 | 62.8 | 55.1 | 52.9 | 52.0 | 53.2 | 52.0 dB (N = 3072) | 59.9 dB |
| Fixed, no radix-2², s2.16 (RTL before 2026-12-07) | 77.8 | 68.5 | 57.8 | 55.1 | 42.9 | 52.0 | 44.1 | 42.9 dB (N = 2916) | 56.3 dB |
| Balanced + radix-2², s2.15 (study) | 71.6 | 65.5 | 56.9 | 49.0 | 46.9 | 46.0 | 47.1 | 46.0 dB (N = 3072) | 53.9 dB |
| Balanced + radix-2², s2.14 (study) | 65.2 | 59.3 | 50.7 | 42.9 | 40.9 | 40.0 | 41.1 | 40.0 dB (N = 3072) | 47.9 dB |

The radix-2² pairs alone change the SQNR by less than 0.3 dB (fixed: min
42.9 dB both ways; balanced: min 52.0 dB both ways). The balanced schedule
gains up to 9.1 dB on sizes with many 3s and 5s and changes nothing on
sizes with only one 3 (N = 1536, 3072).

The CSV `model/results/sqnr_ip.csv` is a local result (`model/results*` is
in `.gitignore`). Regenerate it with `model/sqnr_ip.py`
([Python model](python_model.md)).

Observations:

- The SQNR falls by about 3 dB for each doubling of N. Each additional stage
  adds rounding noise.
- With the balanced schedule, the worst sizes are the pure 2^a x 3 sizes
  (only one non-radix-2 stage, so nothing to balance). With the fixed
  schedule, the worst sizes were those with many 3s and 5s
  (N = 2916 = 4 x 3^6: 42.9 dB).
- A data word one bit narrower (s2.15) with the balanced schedule still has
  a better worst case (46.0 dB) than the old s2.16 fixed design (42.9 dB).
  On this device the narrower word saves little: the FIFO and ROM words
  still need a 36-bit BRAM lane, and the LUTRAM packing (6 bits per RAM32M)
  does not change from 36 to 34 bits.

Older results of the fixed design with other stimuli (16-QAM, coherent tone,
rounding-mode sweep) are produced by `model/sqnr_sweep.py`.
`model/evm_5g.py` compares the DFT error with the 3GPP TS 38.101-1
transmitter EVM limits (QPSK 17.5 %, 16QAM 12.5 %, 64QAM 8 %, 256QAM 3.5 %)
for all sizes and modulations (it uses the current IP model).

## 4.7 How to change a width

1. Change the model first. The options differ per script:

   | Script | Data and coefficient width | Product fraction bits (22) |
   |---|---|---|
   | `model/chain_ref.py` | `--int`, `--frac`, `--coeff-int`, `--coeff-frac` | hard-coded `preadder_internal_frac=22` |
   | `model/stage_ref.py` | `--int`, `--frac`, `--coeff-int`, `--coeff-frac` (twiddle: constant `TWIDDLE_DTYPE`) | hard-coded `preadder_internal_frac=22` |
   | `model/preadder_ref.py` | `--int`, `--frac`, `--coeff-int`, `--coeff-frac` | `--internal-frac` |
   | `model/twiddle_rom_ref.py` | `--int`, `--frac` (twiddle) | - |
   | `model/sqnr_sweep.py` | `--dtype`, `--twiddle-dtype`, `--coeff-dtype` | `--internal-frac` |
   | `model/evm_5g.py` | constants `DATA_DTYPE`, `COEFF_DTYPE`, `TWIDDLE_DTYPE` | hard-coded |
2. Change the constants in `rtl/src/mr_fft_pkg.vhd`. Keep the DSP48E1 port
   limits (25 x 18 multiplier, 48-bit P) in mind.
3. Regenerate all golden vectors and run the full regression
   ([Verification](verification.md)).
4. Run the SQNR sweep to see the effect.
