# 5. Python model

The folder `model/` holds a floating-point model, a bit-exact fixed-point
model of the IP, the golden-vector generators for the testbenches and the
accuracy studies.

## 5.1 Installation

The scripts use Python 3 (tested with 3.14) and these packages:

| Package | Tested version | Use |
|---|---|---|
| numpy | 2.5.2 | Arrays, reference FFT |
| scipy | 1.18.1 | Reference FFT in some scripts |
| fxpmath | 0.4.10 | Reference quantizer (slow path) |
| matplotlib | 3.11.1 | Plots |

```bash
python3 -m venv .venv
.venv/bin/pip install -r model/requirements.txt
```

Run the scripts from the repository root, for example
`.venv/bin/python model/chain_ref.py`. The scripts import each other from
the `model/` folder, and the generators write to `rtl/tb/` with paths
relative to the repository root.

## 5.2 Files

| File | Type | Description |
|---|---|---|
| `mr_fft_ip.py` | **IP model** | Bit-exact model of the full IP chain: slot placement, scaling schedule, radix-2² rotation modes, final scaler, digit-reverse permutation |
| `mixed_radix_fft_fxp.py` | **Reference model** | Bit-exact fixed-point model of the stage, preadder, rotator, twiddle sources and final scaler |
| `mixed_radix_fft.py` | Model | Floating-point stage model (first version of the architecture) |
| `utils.py` | Library | `Fifo` (shift register model), `digit_reverse()` |
| `chain_ref.py` | Generator | Golden vectors for `tb_mr_fft_top` -> `rtl/tb/chain_vectors.csv` |
| `stage_ref.py` | Generator | Golden vectors for the stage testbenches -> `rtl/tb/stage_vectors*_pkg.vhd` |
| `preadder_ref.py` | Generator | Golden vectors for `tb_mr_fft_preadder_gen` -> `rtl/tb/preadder_vectors_pkg.vhd` |
| `twiddle_rom_ref.py` | Generator | Golden vectors for `tb_twiddle_rom_gen` -> `rtl/tb/twiddle_vectors_pkg.vhd` |
| `sqnr_ip.py` | Study | SQNR of the IP model for variants (scaling schedule, radix-2², data width), all sizes |
| `sqnr_sweep.py` | Study | SQNR of the older fixed-schedule chain against FFT size and rounding mode, CSV and plot |
| `test_sqnr_plot.py` | Study | Chain runner, stimulus generators, scaling schedules, SQNR plots (used by `sqnr_sweep.py`) |
| `sweep_config.json` | Data | Example settings for `test_sqnr_plot.py --sweep-file` |
| `evm_5g.py` | Study | EVM of the DFT against the 3GPP TS 38.101-1 limits, all sizes and modulations |
| `pynq_fft_test.py` | Board | Self-contained PYNQ helpers: config table, pack, unpack, reorder, analysis |
| `decomposition_configs.py` | Utility | Prints the size decomposition (2, 3, 5 counts) of the supported sizes |
| `test_fxp.py`, `test.py`, `test_preadder_simple.py` | Old tests | Early experiments. They do not use the current RTL conventions. |
| `verilog_const_multiplier.py` | Third party | Interactive generator for Verilog constant multipliers (not used by the flow) |

## 5.3 Fixed-point model (`mixed_radix_fft_fxp.py`)

### 5.3.1 Classes and RTL counterparts

| Model class or function | RTL counterpart | Notes |
|---|---|---|
| `_Quantizer` | `resize(...)` calls | Rounding modes `floor` (= `fixed_truncate`), `around` (ties to even), `half_up` (+ half LSB, then floor). Overflow `wrap` or `saturate`. A fast integer path is bit-identical to the fxpmath path (`USE_REFERENCE_FXP = False`). |
| `supported_fft_sizes()` | `f_fft_sizes` | The 53 sizes |
| `MixedRadix_PreAdder_FXP` | `mr_fft_preadder` | `capability` 5/3/2 = RTL `G_CAPABILITY` 2/1/0. `exit_round=True` and `internal_frac=22` give the RTL arithmetic. |
| `TwiddleOctantROM` | `twiddle_rom` | Same storage levels and folds. One flat ROM, `reconfigure()` selects the config. |
| `TwiddleROM` | - | Exact reference table (default `twiddle_source`) |
| `TwiddleGenerator`, `SinCosLUT` | - | Alternative twiddle source with a phase accumulator. Not in the RTL. |
| `MixedRadix_Rotator_FXP` | `mr_fft_rotator` | One complex multiply and one rounding |
| `RadixPhaseController` | `mr_fft_phase_delay_gen` | `phase`, `delay_cnt` |
| `MixedRadix_SDF_stage_counter_ctrl_FXP` | `mr_fft_stage` | One call of `calculate()` = one input sample, one output sample. `rot_mode` = `'normal'`, `'trivial'` (radix-2² pair-first, `G_ROT_MODE = 1`) or `'deferred'` (pair-second, `G_TW_DEFER`). `parity0` sets the start block parity. |
| `MixedRadix_FinalScaler_FXP` | `mr_fft_scaler` | `quantized_scale_frac=21` uses the RTL constant |

### 5.3.2 Model and RTL differences

The model is **sample-exact, not cycle-exact**:

- One `calculate()` call takes one input sample and returns one output
  sample. The model has no handshake, no pipeline latency and no stall.
- The model stage writes the butterfly outputs back into the delay FIFOs
  (classical SDF). The RTL capability 1 and 2 stages use separate result
  FIFOs. The output sequence is the same.
- The chain output is valid from call index N - 1 (the sum of
  (r - 1) x N_i / r over the stages). A stage output is valid from call
  index N_i - N_i / r.
- Bypassed slots do not change the values, so the model chain contains only
  the active stages.

The testbenches compare the output values in order and ignore the timing.

### 5.3.3 RTL settings

Use `mr_fft_ip.build_chain(n)` or `mr_fft_ip.run_stream(n, samples)`: they
build the stages exactly as the RTL places them. For a stage alone, these
arguments give the RTL behavior:

| Argument | Value |
|---|---|
| `dtype`, `coeff_dtype`, `twiddle_dtype` | `'fxp-s18/16'` |
| `overflow` | `'wrap'` |
| `rounding` | `'half_up'` |
| `twiddle_source` | `'octant'` |
| `preadder_exit_round` | `True` |
| `preadder_internal_frac` | `22` |
| `preadder_shift_bits` | the exit shift of the stage (`mr_fft_ip.shift_schedule`), or `None` for the fixed 1, 2, 3 |
| `rot_mode`, `parity0` | from `mr_fft_ip.rot_modes` and the chain position (see `build_chain`) |
| `stage_index` | `0` |
| `capability` | the radix, or the slot capability (5, 3, 2) |

### 5.3.4 Example: model of the full IP for one frame

```python
import sys
sys.path.insert(0, "model")
import numpy as np
import mr_fft_ip as ip

n = 60
rng = np.random.default_rng(1)
x = np.round((rng.uniform(-.5, .5, n) + 1j * rng.uniform(-.5, .5, n)) * 2**16) / 2**16
out, lat = ip.run_stream(n, list(x) + [0j] * n)       # one frame + one flush frame
frame = np.array(out[lat:lat + n])                    # IP output order (digit-reversed)
y = frame[ip.digit_reverse_perm(n)]                   # natural bin order
print("max error [LSB]:", np.max(np.abs(y - np.fft.fft(x) / n)) * 2**16)   # about 1.5
```

`run_stream()` takes the options `scaling` (`'balanced'` or `'fixed'`),
`r22` (`True` or `False`) and the word widths (`word_int`, `word_frac`,
`coeff_int`, `coeff_frac`). The defaults are the RTL defaults
(`DEFAULT_SCALING`, `DEFAULT_R22`), which must agree with
`c_balanced_scaling` and `c_use_r22` in `mr_fft_pkg.vhd`.

**Model chain and block parity.** In a model chain, a stage also counts the
invalid samples during the latency of the earlier stages; the RTL counts
only valid beats. This does not matter for normal stages, but the deferred
radix-2² twiddle depends on the block parity. `build_chain` thus gives each
stage the parity of the first block it sees (`parity0`).

## 5.4 Golden-vector generators

Run them from the repository root. Each generator prints a summary.

| Command | Output | Testbench |
|---|---|---|
| `.venv/bin/python model/chain_ref.py` | `rtl/tb/chain_vectors.csv` (runtime file, not in git) | `tb_mr_fft_top` |
| `.venv/bin/python model/stage_ref.py --cap 2` | `rtl/tb/stage_vectors_pkg.vhd` | `tb_mr_fft_stage` |
| `.venv/bin/python model/stage_ref.py --cap 1` | `rtl/tb/stage_vectors_cap1_pkg.vhd` | `tb_mr_fft_stage_cap1` |
| `.venv/bin/python model/stage_ref.py --cap 0` | `rtl/tb/stage_vectors_cap0_pkg.vhd` | `tb_mr_fft_stage_cap0` |
| `.venv/bin/python model/preadder_ref.py` | `rtl/tb/preadder_vectors_pkg.vhd` | `tb_mr_fft_preadder_gen` |
| `.venv/bin/python model/twiddle_rom_ref.py` | `rtl/tb/twiddle_vectors_pkg.vhd` and `tw_vectors/twiddle_rom_vectors.txt` (not in git) | `tb_twiddle_rom_gen` |

`make -C scripts vectors` runs all of these commands. With their defaults,
the generators reproduce the checked-in vector packages exactly.

Common options: `--int`, `--frac`, `--coeff-int`, `--coeff-frac` (word
formats), `--seed` (random stimulus). `chain_ref.py` also has `--sizes`
(default `12 24 48 60 96 120 192 300 1536 2916 3240`), `--csv`,
`--scaling {fixed,balanced}` and `--r22 / --no-r22` (defaults: the RTL
defaults). `--scaling fixed --no-r22` gives the vectors of the design before
2026-12-07.

The stimulus of `chain_ref.py` and `stage_ref.py` per config is: a ramp frame,
a seeded random frame (codes within ±2^14, that is ±0.25) and a zero flush
frame. The expected stream is the 2 data frames after the latency.

## 5.5 Accuracy studies

### SQNR of the IP model (variants)

```bash
.venv/bin/python model/sqnr_ip.py                               # 6 variants, 53 sizes, 16 frames
.venv/bin/python model/sqnr_ip.py --sizes 60 3240 --frames 4 --variants balanced:r22:16 fixed:nor22:16
```

Variant syntax: `<fixed|balanced>:<r22|nor22>:<fraction bits>`. Stimulus:
complex white Gaussian noise at -1 dBFS peak. Output:
`model/results/sqnr_ip.csv` and a summary (min, mean, max per variant).

### SQNR sweep of the older chain

```bash
.venv/bin/python model/sqnr_sweep.py                       # 15 sizes, single tone
.venv/bin/python model/sqnr_sweep.py --all --signal noise --frames 64 --out-dir model/results/noise
.venv/bin/python model/sqnr_sweep.py --sizes 60 360 3240 --signal qam16
```

Options: `--signal {single_tone, sine, ramp, multitone, qam16, noise}`,
`--frames`, `--sizes`, `--all` (all 53 sizes, about 1 hour), `--out-dir`.
Output: `sqnr_rounding_sweep.csv`, `.png`, `.pdf` in the output folder.

### Single-chain study with plots

```bash
.venv/bin/python model/test_sqnr_plot.py --n-expr "5*3*3*3*3*2*2*2" --signal single_tone
.venv/bin/python model/test_sqnr_plot.py --sweep-file model/sweep_config.json
```

Options: `--dtypes`, `--twiddle_dtype`, `--input_dtype`, `--coeff_dtype`,
`--output_dtype`, `--rounding {floor, around, half_up}`,
`--scaling {fixed, balanced}`, `--preadder-round`, `--internal-frac`,
`--out-dir`.

### 5G NR EVM

```bash
.venv/bin/python model/evm_5g.py                           # 53 sizes x 4 modulations
.venv/bin/python model/evm_5g.py --sizes 12 3240 --mods qam256
```

Options: `--mods {qpsk, qam16, qam64, qam256}`, `--frames`, `--peak`
(default 0.9), `--budget` (EVM budget for the PASS line, %), `--jobs`, `--csv`.

## 5.6 Board helpers (`pynq_fft_test.py`)

Copy this one file to the PYNQ board. It needs only numpy (matplotlib is
optional). Main functions:

| Function | Description |
|---|---|
| `list_configs()`, `config_sel(n)` | `CONFIG_SEL` to N table |
| `make_signal(kind, n)` | Test signals: `tone`, `qam16`, `ramp`, ... |
| `pack(x)`, `unpack(w)` | Complex samples to and from 64-bit beats |
| `natural_order(frame, n)` | Digit-reversed to natural bin order |
| `reference(x, n)` | `np.fft.fft(x) / n` |
| `analyze(x, captured, n)` | Unpack, reorder, plot and print the SQNR |

The file has a usage example in its header. `hw/mr_fft.ipynb` is the board
notebook that uses these functions.
