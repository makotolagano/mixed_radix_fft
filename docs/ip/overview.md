# 1. Overview

## 1.1 Function

The `mr_fft` IP calculates the forward discrete Fourier transform (DFT) of a
stream of complex samples, or the inverse DFT (IFFT mode, selected with the
size):

```
X[k] = (1/N) * sum_{n=0}^{N-1} x[n] * exp(-j*2*pi*n*k/N),   k = 0 .. N-1
```

The IP divides the result by N, so the output has the same scale as the input
(the X/N convention). The output order is mixed-radix digit-reversed. The host
software puts the bins in natural order (see
[Interfaces, section 2.6](interfaces.md#26-output-order-digit-reversal)).

The supported sizes are the 5G NR DFT-s-OFDM transform-precoder sizes
(3GPP TS 38.211): N = 12 x 2^a x 3^b x 5^c, with N <= 3300. This gives 53
sizes from 12 to 3240. Software selects the size at run time through one
register. A new bitstream is not necessary.

## 1.2 Features

- 53 run-time selectable FFT sizes, 12 to 3240 points.
- Forward or inverse transform, selected at run time (`CTRL.IFFT`, swap
  method, same latency and throughput).
- Continuous stream: one complex sample per clock cycle at the input and the
  output. Back-to-back frames do not need gaps.
- Single-path delay feedback (SDF) pipeline with 11 reconfigurable stages:
  5 radix-2, 3 radix-2/3 and 3 radix-2/3/5 stages.
- One clock domain. Ready/valid handshake on both stream ports, with full
  back-pressure support.
- AXI4-Lite control interface: size select with a shadow register, a
  safe COMMIT and a CANCEL, status, in-flight counter and framing error flag.
- Output `o_last` comes from an internal frame counter. The IP checks the
  input `i_last` and sets a sticky error flag if it is at the wrong position.
- s2.16 data words. Half-up rounding at each stage exit, balanced scaling
  schedule and a final 2^shift/N scaler (21-bit quantized constant, half-up
  rounding).
- Radix-2² pairs on the first six slots: slots 0, 2 and 4 need no twiddle
  ROM and no multiplier.
- Twiddle factors in grouped ROM tables with octant symmetry. All tables are
  calculated at elaboration time from two constants.
- Bit-exact with the Python model `model/mixed_radix_fft_fxp.py`.

## 1.3 Supported FFT sizes

The `CONFIG_SEL` register value is the index of N in this ascending list.
[Interfaces, section 2.5](interfaces.md#25-configuration-table) gives the
full table with the stage placement and the scaler code of each size.

| CONFIG_SEL | N | CONFIG_SEL | N | CONFIG_SEL | N | CONFIG_SEL | N |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 0 | 12 | 14 | 288 | 28 | 900 | 42 | 1944 |
| 1 | 24 | 15 | 300 | 29 | 960 | 43 | 2160 |
| 2 | 36 | 16 | 324 | 30 | 972 | 44 | 2304 |
| 3 | 48 | 17 | 360 | 31 | 1080 | 45 | 2400 |
| 4 | 60 | 18 | 384 | 32 | 1152 | 46 | 2592 |
| 5 | 72 | 19 | 432 | 33 | 1200 | 47 | 2700 |
| 6 | 96 | 20 | 480 | 34 | 1296 | 48 | 2880 |
| 7 | 108 | 21 | 540 | 35 | 1440 | 49 | 2916 |
| 8 | 120 | 22 | 576 | 36 | 1500 | 50 | 3000 |
| 9 | 144 | 23 | 600 | 37 | 1536 | 51 | 3072 |
| 10 | 180 | 24 | 648 | 38 | 1620 | 52 | 3240 |
| 11 | 192 | 25 | 720 | 39 | 1728 | | |
| 12 | 216 | 26 | 768 | 40 | 1800 | | |
| 13 | 240 | 27 | 864 | 41 | 1920 | | |

Two constants in `rtl/src/mr_fft_pkg.vhd` define this set:
`c_fft_size_base = 12` and `c_max_fft_size = 3300`. If you change them, the
elaboration functions calculate a new set of sizes, slots, tables and FIFO
depths. Regenerate the golden vectors and run the regression after such a
change.

## 1.4 Block diagram

```mermaid
flowchart LR
    subgraph TOP["mr_fft_top"]
        direction LR
        REG["AXI4-Lite registers<br/>shadow / active config<br/>COMMIT, STATUS, IN_FLIGHT"]
        GATE["input gate<br/>(closed during COMMIT)"]
        subgraph CHAIN["mr_fft_chain (11 slots)"]
            direction LR
            S0["slot 0<br/>radix-2"] --> S1["slot 1<br/>radix-2"] --> S2["slot 2<br/>radix-2"] --> S3["slot 3<br/>radix-2"] --> S4["slot 4<br/>radix-2"]
            S4 --> S5["slot 5<br/>radix-2/3"] --> S6["slot 6<br/>radix-2/3"] --> S7["slot 7<br/>radix-2/3"]
            S7 --> S8["slot 8<br/>radix-2/3/5"] --> S9["slot 9<br/>radix-2/3/5"] --> S10["slot 10<br/>radix-2/3/5"]
        end
        SCL["mr_fft_scaler<br/>x 2^shift / N"]
        FRM["frame counters<br/>o_last, FRAMING_ERR"]
        GATE --> CHAIN --> SCL
        REG -- "active config select" --> CHAIN
        REG -- "SCALE code" --> SCL
    end
    IN(["input stream<br/>i_sample, i_valid, i_last / o_ready"]) --> GATE
    SCL --> OUT(["output stream<br/>o_sample, o_valid, o_last / i_ready"])
    AXI(["AXI4-Lite"]) <--> REG
```

Each FFT size uses only the slots that its factors need. The other slots are
in bypass: they move the samples through a short skid FIFO and do not change
them. For example, N = 60 = 2 x 2 x 3 x 5 uses slots 0, 1, 5 and 8.

## 1.5 Performance

| Item | Value | Source |
|---|---|---|
| Throughput | 1 sample per clock cycle, continuous | Design target. Simulation: 3 back-to-back frames, 0 input stall cycles, gapless output, for N = 12, 60, 300, 1536, 3240 |
| Clock frequency | 131.6 MHz (7.6 ns, WNS +0.043 ns) | `hw/mr_fft_top_timing_summary_routed.rpt`, XC7Z020-1 |
| Latency, first input to first output | N + 40 to N + 109 cycles (5 sizes measured) | GHDL measurement, see [Interfaces, section 2.7](interfaces.md#27-latency) |
| SQNR, white noise at -1 dBFS peak | 78.0 dB (N = 12) to 52.0 dB (N = 3072) | `model/sqnr_ip.py`, see [Fixed-point design](fixed_point.md#46-accuracy) |

## 1.6 Resources

Vivado 2022.2, XC7Z020-1CLG400, placed design (`hw/mr_fft_top_utilization_placed.rpt`):

| Resource | Used | Available | Utilization |
|---|---:|---:|---:|
| Slice LUTs | 17538 | 53200 | 33.0 % |
| of which LUT as distributed RAM | 1536 | 17400 | 8.8 % |
| Slice registers | 12780 | 106400 | 12.0 % |
| Block RAM tiles (36 Kb) | 34 | 140 | 24.3 % |
| DSP48E1 | 72 | 220 | 32.7 % |

These numbers are for the source before the changes of 2026-12-07. The
current source needs 53 DSP48E1 (computed) and about 15 BRAM tiles
(calibrated model, [Implementation](implementation.md#block-ram-estimate-model-of-the-vivado-mapping)),
and fewer LUTs and FFs (estimates in [PPA optimization study](ppa_optimizations.md)). See
[Implementation](implementation.md#74-resource-utilization)), which also gives
the breakdown.

## 1.7 Deliverables

| Item | Location |
|---|---|
| RTL source | `rtl/src/` |
| Testbenches and golden vectors | `rtl/tb/` |
| Python models and vector generators | `model/` |
| Simulation and project scripts | `scripts/` |
| PYNQ-Z2 bitstream, hardware handoff, notebook, Vivado reports | `hw/` |
| Thesis and figures | `docs/thesis/` |
