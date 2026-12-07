# mr_fft IP documentation

This folder is the reference documentation of the `mr_fft` IP. The IP is a
streaming mixed-radix (2/3/5) FFT for FPGAs, written in VHDL-2008. A bit-exact
Python fixed-point model is the reference for the RTL.

## Documents

| # | Document | Contents | Read it if you... |
|---|---|---|---|
| 1 | [Overview](overview.md) | Features, supported FFT sizes, performance, block diagram | are new to the IP |
| 2 | [Interfaces and programming](interfaces.md) | Ports, AXI4-Stream format, AXI4-Lite register map, programming sequence, output order, latency | integrate the IP or write software for it |
| 3 | [Architecture](architecture.md) | Chain and slots, stage microarchitecture, preadder, rotator, twiddle ROM, FIFOs, flow control, scaler | change or review the RTL |
| 4 | [Fixed-point design](fixed_point.md) | Number formats, rounding, scaling schedule, final scaler, SQNR | change widths or check accuracy |
| 5 | [Python model](python_model.md) | Model structure, RTL-to-model map, scripts | use or change the model |
| 6 | [Verification](verification.md) | Testbenches, golden-vector flow, how to run, coverage gaps | run or extend the tests |
| 7 | [Implementation](implementation.md) | Vivado and PYNQ flow, resources, timing, board test | build a bitstream or run on hardware |
| 8 | [Known limitations](limitations.md) | Open items and items to fix | plan the next work |
| 9 | [PPA optimization study](ppa_optimizations.md) | Ranked resource, timing and power optimizations, prototype patches | plan an area or timing reduction |

## Quick facts

| Item | Value |
|---|---|
| Transform | Forward or inverse DFT, output scaled by 1/N |
| FFT sizes | 53 sizes, N = 12 x 2^a x 3^b x 5^c, 12 <= N <= 3240 |
| Architecture | Single-path delay feedback (SDF), decimation in frequency, 11 stages, radix-2² pairs on slots 0 to 5 |
| Throughput | 1 complex sample per clock cycle, continuous |
| Data format | s2.16 per component (18 bits), real and imaginary |
| Output order | Mixed-radix digit-reversed (software reorders) |
| Interfaces | AXI4-Stream style input and output (64-bit beat), AXI4-Lite control |
| Clock and reset | 1 clock, synchronous active-high reset (`mr_fft_top`) or active-low (`mr_fft_top_wrap`) |
| Reference device | Zynq-7000 XC7Z020-1CLG400 (PYNQ-Z2) |
| Reference result | 131.6 MHz (7.6 ns met), 17538 LUTs, 12780 FFs, 34 BRAM tiles, 72 DSP48E1 (source before the 2026-12-07 changes; the current source needs 53 DSP48E1 and about 15 BRAM tiles, model estimate) |

## Other sources

- Thesis (LaTeX): [`docs/thesis/main.tex`](../thesis/main.tex). It gives the
  theory (DFT, mixed-radix FFT, digit inversion) and the design rationale.
- Diagrams (draw.io): [`docs/diagrams/`](../diagrams/).
- Claude Code skills for this IP: `.claude/skills/fpga-rtl-designer` and
  `.claude/skills/fpga-verification-engineer`.

## Conventions in these documents

- `sN.F` is a signed fixed-point number with N integer bits (sign bit
  included) and F fraction bits. Example: s2.16 is `sfixed(1 downto -16)`.
- "Slot" is one stage position in the chain (0 to 10). "Capability" is the
  set of radices that a slot can compute.
- "Beat" is one accepted transfer on a stream interface (valid and ready high
  at a rising clock edge).
- File references are relative to the repository root.
