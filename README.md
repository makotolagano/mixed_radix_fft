# mr_fft: streaming mixed-radix FFT IP for FPGAs

`mr_fft` is a run-time reconfigurable, streaming FFT core in VHDL-2008. It
calculates the 53 FFT sizes N = 12 x 2^a x 3^b x 5^c (12 to 3240) of the 5G NR
DFT-s-OFDM transform precoder. It accepts and delivers one complex sample per
clock cycle. A bit-exact Python fixed-point model is the reference for the
RTL.

```mermaid
flowchart LR
    IN(["AXI4-Stream in<br/>s2.16 complex"]) --> C["11-stage SDF chain<br/>5 x radix-2, 3 x radix-2/3, 3 x radix-2/3/5<br/>radix-2² pairs, balanced scaling"] --> S["scaler<br/>x 2^shift / N"] --> OUT(["AXI4-Stream out<br/>X[k]/N, digit-reversed"])
    AXI(["AXI4-Lite"]) --> C
```

## Key features

| Item | Value |
|---|---|
| FFT sizes | 53, selected at run time through one register |
| Throughput | 1 complex sample per clock, back-to-back frames |
| Transform | Forward or inverse DFT, output scaled by 1/N |
| Data | s2.16 (18 bits) real and imaginary |
| Interfaces | 64-bit AXI4-Stream style input and output, AXI4-Lite control |
| Reference result | XC7Z020-1 (PYNQ-Z2), older source: 131.6 MHz, 17.5k LUTs, 12.8k FFs, 34 BRAM tiles, 72 DSP48E1. Current source: 53 DSP48E1 (computed), about 15 BRAM tiles (calibrated model); LUT, FF and timing need a new Vivado run |
| Accuracy | SQNR 78 dB (N = 12) to 52 dB (N = 3072), white noise at -1 dBFS peak |
| Verification | Self-checking GHDL testbenches, bit-exact against the Python model; board test on PYNQ-Z2 |

## Documentation

The full IP documentation is in [`docs/ip/`](docs/ip/README.md):

1. [Overview](docs/ip/overview.md): features, sizes, performance
2. [Interfaces and programming](docs/ip/interfaces.md): ports, register map, programming sequence, output order
3. [Architecture](docs/ip/architecture.md): chain, stages, preadder, rotator, twiddle ROM, flow control
4. [Fixed-point design](docs/ip/fixed_point.md): formats, rounding, scaling, SQNR
5. [Python model](docs/ip/python_model.md): model and scripts
6. [Verification](docs/ip/verification.md): testbenches and how to run them
7. [Implementation](docs/ip/implementation.md): Vivado, PYNQ, resources, timing
8. [Known limitations](docs/ip/limitations.md)

The thesis ([`docs/thesis/main.tex`](docs/thesis/main.tex)) gives the theory
and the design rationale.

## Repository layout

| Path | Contents |
|---|---|
| `rtl/src/` | IP source (VHDL-2008) |
| `rtl/tb/` | Self-checking testbenches and generated golden vectors |
| `model/` | Python floating-point and bit-exact fixed-point models, vector generators, SQNR and EVM studies, PYNQ helpers |
| `scripts/` | GHDL Makefile, Vivado project script, file lists |
| `hw/` | PYNQ-Z2 bitstream, hardware handoff, board notebook, Vivado reports |
| `docs/ip/` | IP documentation (Markdown) |
| `docs/thesis/`, `docs/diagrams/` | Thesis (LaTeX) and draw.io diagrams |
| `.claude/skills/` | Claude Code skills: `fpga-rtl-designer`, `fpga-verification-engineer` |

## Quick start

**1. Install the Python model**

```bash
python3 -m venv .venv
```

```bash
.venv/bin/pip install -r model/requirements.txt
```

**2. Run the RTL regression** (GHDL 6 or later, from the repository root)

```bash
make -C scripts sim-all
```

Each testbench prints `TB PASS`. See [Verification](docs/ip/verification.md).

**3. Use the IP from software**

1. Write the size index (0 to 52) to `CONFIG_SEL` (0x0C).
2. Write `0x1` to `CTRL` (0x04) for an FFT, or `0x5` for an IFFT.
3. Read `STATUS` (0x08) until bit 0 is 0.
4. Send frames of N samples. Receive N samples per frame.
5. Reorder the output from digit-reversed to natural order.

See [Interfaces and programming](docs/ip/interfaces.md) and
`model/pynq_fft_test.py`.

## Status

The RTL, the model, the verification and the PYNQ-Z2 implementation are
complete. Open items are in [Known limitations](docs/ip/limitations.md),
for example the in-core digit reversal. The files in `hw/` come from the
source before the fixes of 2026-12-07 and need a new Vivado run.

## Author

Lazar Dobrić. Master thesis "Efficient Hardware Implementation of a
Mixed-Radix Fast Fourier Transform Algorithm".
