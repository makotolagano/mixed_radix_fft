# 2. Interfaces and programming

This document describes the external view of the IP: ports, stream format,
register map, programming sequence, output order and latency. The source is
`rtl/src/mr_fft_top.vhd`.

## 2.1 Top-level entities

| Entity | File | Use |
|---|---|---|
| `mr_fft_top` | `rtl/src/mr_fft_top.vhd` | The IP. Active-high synchronous reset. Generic `G_PIPELINE`. |
| `mr_fft_top_wrap` | `rtl/src/mr_fft_top_wrap.vhd` | Wrapper for a Vivado block design. Active-low reset `i_reset_n`, `G_PIPELINE => true`. Same ports otherwise. |

### Generics of `mr_fft_top`

| Generic | Type | Default | Description |
|---|---|---|---|
| `G_PIPELINE` | boolean | `true` | `true` puts register stages in the preadders (3 cycles in radix-2/3 and radix-2/3/5 stages) and in the rotators (5 cycles). `false` makes them combinational. Only `true` is verified and implemented. |

The FFT sizes are not generics. They come from the package constants
`c_fft_size_base` and `c_max_fft_size` in `rtl/src/mr_fft_pkg.vhd`.

## 2.2 Ports

All signals are synchronous to the rising edge of `i_clk`.

### Clock and reset

| Port | Dir | Width | Description |
|---|---|---:|---|
| `i_clk` | in | 1 | Clock. One clock domain for the full IP. |
| `i_reset` | in | 1 | Synchronous reset, active high. Hold it for at least 1 clock cycle. In `mr_fft_top_wrap` the port is `i_reset_n`, active low. |

### Input stream (AXI4-Stream slave)

| Port | Dir | Width | AXI4-Stream name | Description |
|---|---|---:|---|---|
| `i_sample` | in | 64 | TDATA | One complex sample. See [section 2.3](#23-stream-data-format). |
| `i_valid` | in | 1 | TVALID | The source has a sample on `i_sample`. |
| `i_last` | in | 1 | TLAST | Last sample of a frame. The IP only checks it. See [section 2.8](#28-frame-markers). |
| `o_ready` | out | 1 | TREADY | The IP can accept a sample. Low during a COMMIT and when the pipeline is full. |

### Output stream (AXI4-Stream master)

| Port | Dir | Width | AXI4-Stream name | Description |
|---|---|---:|---|---|
| `o_sample` | out | 64 | TDATA | One complex output bin. See [section 2.3](#23-stream-data-format). |
| `o_valid` | out | 1 | TVALID | The IP has a bin on `o_sample`. |
| `o_last` | out | 1 | TLAST | Last bin of a frame (internal counter, modulo N). |
| `i_ready` | in | 1 | TREADY | The sink can accept a bin. Low `i_ready` stops the output. The pipeline then fills, and `o_ready` goes low. |

There is no TKEEP, TSTRB, TID or TUSER signal. A transfer occurs at a rising
edge when valid and ready are both high. The IP keeps `o_sample` and `o_last`
stable while `o_valid = 1` and `i_ready = 0`.

### Control (AXI4-Lite slave)

| Port | Dir | Width | Description |
|---|---|---:|---|
| `s_axi_awaddr` | in | 8 | Write address (byte address) |
| `s_axi_awvalid`, `s_axi_awready` | in, out | 1 | Write address handshake |
| `s_axi_wdata` | in | 32 | Write data |
| `s_axi_wstrb` | in | 4 | Write strobes. **Not used.** Each write writes the full register. |
| `s_axi_wvalid`, `s_axi_wready` | in, out | 1 | Write data handshake |
| `s_axi_bresp` | out | 2 | Always `00` (OKAY) |
| `s_axi_bvalid`, `s_axi_bready` | out, in | 1 | Write response handshake |
| `s_axi_araddr` | in | 8 | Read address (byte address) |
| `s_axi_arvalid`, `s_axi_arready` | in, out | 1 | Read address handshake |
| `s_axi_rdata` | out | 32 | Read data |
| `s_axi_rresp` | out | 2 | Always `00` (OKAY) |
| `s_axi_rvalid`, `s_axi_rready` | out, in | 1 | Read data handshake |

AXI4-Lite behavior:

- The write channel and the read channel are independent. Each accepts one
  transaction at a time.
- A write starts only when `s_axi_awvalid` and `s_axi_wvalid` are both high.
  The slave then sets `awready` and `wready` for one cycle. The handshake
  completes at the next clock edge, and the slave sets `bvalid` after it.
- A read sets `arready` for one cycle after `arvalid`. After the address
  handshake, the slave sets `rvalid` with the read data.
- `bvalid` and `rvalid` come only after the address (and data) handshake, as
  the AXI specification requires.
- The address decode compares all 8 address bits. Use the word-aligned
  addresses of [section 2.4](#24-register-map). A write to an unknown address
  has no effect. A read from an unknown address returns 0.

## 2.3 Stream data format

One 64-bit beat carries one complex sample. Both components are s2.16
two's-complement codes (`sfixed(1 downto -16)`, range -2.0 to +1.99998,
LSB = 2^-16).

| Bits | Field | Format |
|---|---|---|
| 17:0 | Real part | s2.16 |
| 35:18 | Imaginary part | s2.16 |
| 63:36 | Not used | The IP ignores them at the input and drives 0 at the output |

**Input level.** Keep the peak magnitude of each component at or below
about 0.9 (-1 dBFS). The datapath uses wrap overflow, not saturation. The
verification and SQNR results use this input contract.

Python packing example (a short form of `pack()` and `unpack()` in
`model/pynq_fft_test.py`, which also saturate the input codes):

```python
import numpy as np

def pack(x):                       # x: complex array, |re|,|im| <= 0.9
    re = np.round(x.real * 2**16).astype(np.int64) & 0x3FFFF
    im = np.round(x.imag * 2**16).astype(np.int64) & 0x3FFFF
    return (im << 18 | re).astype(np.uint64)

def unpack(w):                     # w: uint64 array from the IP
    w = w.astype(np.int64)
    re = ((w & 0x3FFFF) ^ 0x20000) - 0x20000
    im = (((w >> 18) & 0x3FFFF) ^ 0x20000) - 0x20000
    return (re + 1j * im) / 2**16
```

## 2.4 Register map

Byte addresses, 32-bit registers.

| Offset | Name | Access | Reset | Description |
|---|---|---|---|---|
| 0x00 | `ID` | RO | `0x0FF70100` | IP identification |
| 0x04 | `CTRL` | WO | - | Control, see below. Reads return 0. |
| 0x08 | `STATUS` | RO | `0x00000002` | Status, see below |
| 0x0C | `CONFIG_SEL` | RW | 0 | Shadow configuration select, bits 5:0. Index into the size table. Values above 52 are clamped to 52. |
| 0x10 | `CONFIG_ACTIVE` | RO | 0 | Active configuration select, bits 5:0 |
| 0x14 | `IN_FLIGHT` | RO | 0 | Input beats minus output beats, bits 15:0. 0 means that the IP is empty. |
| 0x18 | `FFT_SIZE` | RO | 12 | N of the active configuration |
| 0x1C | `SCALE` | RO | 2796203 | Final scaler code of the active configuration, bits 24:0, s4.21 two's-complement code (all values are positive and less than 8) |

### CTRL (0x04), write only

| Bit | Name | Description |
|---|---|---|
| 0 | `COMMIT` | 1: start a commit (copy `CONFIG_SEL` and the `IFFT` bit to the active configuration after the IP is empty). 0: no effect. |
| 1 | `CLR_FERR` | 1: clear `STATUS.FRAMING_ERR`. A framing error in the same cycle has priority. |
| 2 | `IFFT` | Transform direction for the commit in the same write: 0 = forward FFT, 1 = inverse FFT ([section 2.10](#210-inverse-fft)). Ignored when bit 0 is 0. |
| 3 | `CANCEL` | 1: clear a pending commit and open the input again. Has priority over `COMMIT` in the same write. |
| 31:4 | - | Not used |

Typical values: `0x1` forward FFT commit, `0x5` inverse FFT commit, `0x2`
clear the framing error, `0x8` cancel a pending commit. A write without bit 0
or bit 3 does not change a pending commit.

### STATUS (0x08), read only

| Bit | Name | Description |
|---|---|---|
| 0 | `BUSY` | 1: a commit is pending. The input is closed (`o_ready = 0`) and the IP waits for `IN_FLIGHT = 0`. |
| 1 | `IDLE` | 1: `IN_FLIGHT = 0` |
| 2 | `IFFT` | Active transform direction: 0 forward, 1 inverse |
| 3 | `FRAMING_ERR` | Sticky. 1: `i_last` was not on the last beat of a frame, or was high on another beat. Clear with `CTRL.CLR_FERR`. |
| 31:4 | - | 0 |

### CONFIG_SEL (0x0C)

Write the index of the FFT size (0 to 52, [section 2.5](#25-configuration-table)).
The write changes only the shadow register. The datapath does not see it until
a commit.

A write of a value above 52 stores 52 (N = 3240). Read `CONFIG_SEL` back to
see the stored value.

## 2.5 Configuration table

The table shows, for each `CONFIG_SEL`: the size N, its factors, the radix that
each slot computes (`-` = bypass), the exit shift of each active stage in
chain order (balanced schedule), the total shift and the final scaler code
(`SCALE` register). `SCALE value = code / 2^21 = 2^shift / N`. With the
radix-2² pairs, an active slot 0, 2 or 4 is always followed by a radix-2
slot. Elaboration functions in `rtl/src/mr_fft_pkg.vhd` calculate these
values (`f_fft_sizes`, `f_slot_configs`, `f_slot_shifts`, `f_fft_scales`).

<!-- generated from the mr_fft_pkg elaboration functions -->
| CONFIG_SEL | N | Factors | Slot radices (slot 0 to 10) | Exit shifts | Total shift | SCALE code | SCALE value |
|---:|---:|---|---|---|---:|---:|---:|
| 0 | 12 | 2^2 x 3 | `22---3-----` | 112 | 4 | 2796203 | 1.333333 |
| 1 | 24 | 2^3 x 3 | `22-2-3-----` | 1112 | 5 | 2796203 | 1.333333 |
| 2 | 36 | 2^2 x 3^2 | `22---33----` | 1122 | 6 | 3728270 | 1.777778 |
| 3 | 48 | 2^4 x 3 | `2222-3-----` | 11112 | 6 | 2796203 | 1.333333 |
| 4 | 60 | 2^2 x 3 x 5 | `22---3--5--` | 1122 | 6 | 2236962 | 1.066667 |
| 5 | 72 | 2^3 x 3^2 | `22-2-33----` | 11122 | 7 | 3728270 | 1.777778 |
| 6 | 96 | 2^5 x 3 | `2222-23----` | 111112 | 7 | 2796203 | 1.333333 |
| 7 | 108 | 2^2 x 3^3 | `22---333---` | 11221 | 7 | 2485513 | 1.185185 |
| 8 | 120 | 2^3 x 3 x 5 | `22-2-3--5--` | 11122 | 7 | 2236962 | 1.066667 |
| 9 | 144 | 2^4 x 3^2 | `2222-33----` | 111122 | 8 | 3728270 | 1.777778 |
| 10 | 180 | 2^2 x 3^2 x 5 | `22---33-5--` | 11222 | 8 | 2982616 | 1.422222 |
| 11 | 192 | 2^6 x 3 | `2222223----` | 1111112 | 8 | 2796203 | 1.333333 |
| 12 | 216 | 2^3 x 3^3 | `22-2-333---` | 111221 | 8 | 2485513 | 1.185185 |
| 13 | 240 | 2^4 x 3 x 5 | `2222-3--5--` | 111122 | 8 | 2236962 | 1.066667 |
| 14 | 288 | 2^5 x 3^2 | `2222-233---` | 1111122 | 9 | 3728270 | 1.777778 |
| 15 | 300 | 2^2 x 3 x 5^2 | `22---3--55-` | 11223 | 9 | 3579139 | 1.706666 |
| 16 | 324 | 2^2 x 3^4 | `22---3333--` | 112212 | 9 | 3314018 | 1.580247 |
| 17 | 360 | 2^3 x 3^2 x 5 | `22-2-33-5--` | 111222 | 9 | 2982616 | 1.422222 |
| 18 | 384 | 2^7 x 3 | `22222223---` | 11111112 | 9 | 2796203 | 1.333333 |
| 19 | 432 | 2^4 x 3^3 | `2222-333---` | 1111221 | 9 | 2485513 | 1.185185 |
| 20 | 480 | 2^5 x 3 x 5 | `2222-23-5--` | 1111122 | 9 | 2236962 | 1.066667 |
| 21 | 540 | 2^2 x 3^3 x 5 | `22---3335--` | 112213 | 10 | 3976822 | 1.896297 |
| 22 | 576 | 2^6 x 3^2 | `22222233---` | 11111122 | 10 | 3728270 | 1.777778 |
| 23 | 600 | 2^3 x 3 x 5^2 | `22-2-3--55-` | 111223 | 10 | 3579139 | 1.706666 |
| 24 | 648 | 2^3 x 3^4 | `22-2-3333--` | 1112212 | 10 | 3314018 | 1.580247 |
| 25 | 720 | 2^4 x 3^2 x 5 | `2222-33-5--` | 1111222 | 10 | 2982616 | 1.422222 |
| 26 | 768 | 2^8 x 3 | `222222223--` | 111111112 | 10 | 2796203 | 1.333333 |
| 27 | 864 | 2^5 x 3^3 | `2222-2333--` | 11111221 | 10 | 2485513 | 1.185185 |
| 28 | 900 | 2^2 x 3^2 x 5^2 | `22---33-55-` | 112222 | 10 | 2386093 | 1.137778 |
| 29 | 960 | 2^6 x 3 x 5 | `2222223-5--` | 11111122 | 10 | 2236962 | 1.066667 |
| 30 | 972 | 2^2 x 3^5 | `22---33333-` | 1122121 | 10 | 2209345 | 1.053498 |
| 31 | 1080 | 2^3 x 3^3 x 5 | `22-2-3335--` | 1112213 | 11 | 3976822 | 1.896297 |
| 32 | 1152 | 2^7 x 3^2 | `222222233--` | 111111122 | 11 | 3728270 | 1.777778 |
| 33 | 1200 | 2^4 x 3 x 5^2 | `2222-3--55-` | 1111223 | 11 | 3579139 | 1.706666 |
| 34 | 1296 | 2^4 x 3^4 | `2222-3333--` | 11112212 | 11 | 3314018 | 1.580247 |
| 35 | 1440 | 2^5 x 3^2 x 5 | `2222-2335--` | 11111222 | 11 | 2982616 | 1.422222 |
| 36 | 1500 | 2^2 x 3 x 5^3 | `22---3--555` | 112232 | 11 | 2863312 | 1.365334 |
| 37 | 1536 | 2^9 x 3 | `2222222223-` | 1111111112 | 11 | 2796203 | 1.333333 |
| 38 | 1620 | 2^2 x 3^4 x 5 | `22---33335-` | 1122122 | 11 | 2651214 | 1.264197 |
| 39 | 1728 | 2^6 x 3^3 | `222222333--` | 111111221 | 11 | 2485513 | 1.185185 |
| 40 | 1800 | 2^3 x 3^2 x 5^2 | `22-2-33-55-` | 1112222 | 11 | 2386093 | 1.137778 |
| 41 | 1920 | 2^7 x 3 x 5 | `222222235--` | 111111122 | 11 | 2236962 | 1.066667 |
| 42 | 1944 | 2^3 x 3^5 | `22-2-33333-` | 11122121 | 11 | 2209345 | 1.053498 |
| 43 | 2160 | 2^4 x 3^3 x 5 | `2222-3335--` | 11112213 | 12 | 3976822 | 1.896297 |
| 44 | 2304 | 2^8 x 3^2 | `2222222233-` | 1111111122 | 12 | 3728270 | 1.777778 |
| 45 | 2400 | 2^5 x 3 x 5^2 | `2222-23-55-` | 11111223 | 12 | 3579139 | 1.706666 |
| 46 | 2592 | 2^5 x 3^4 | `2222-23333-` | 111112212 | 12 | 3314018 | 1.580247 |
| 47 | 2700 | 2^2 x 3^3 x 5^2 | `22---33355-` | 1122132 | 12 | 3181457 | 1.517037 |
| 48 | 2880 | 2^6 x 3^2 x 5 | `222222335--` | 111111222 | 12 | 2982616 | 1.422222 |
| 49 | 2916 | 2^2 x 3^6 | `22---333333` | 11221212 | 12 | 2945794 | 1.404664 |
| 50 | 3000 | 2^3 x 3 x 5^3 | `22-2-3--555` | 1112232 | 12 | 2863312 | 1.365334 |
| 51 | 3072 | 2^10 x 3 | `22222222223` | 11111111112 | 12 | 2796203 | 1.333333 |
| 52 | 3240 | 2^3 x 3^4 x 5 | `22-2-33335-` | 11122122 | 12 | 2651214 | 1.264197 |

## 2.6 Output order (digit reversal)

The chain is a decimation-in-frequency pipeline. It does not reorder the
output. Output beat `m` of a frame holds bin `perm[m]`, where `perm` is the
mixed-radix digit-reverse permutation of the active radices. Software puts the
bins in natural order with this code (from `model/pynq_fft_test.py`):

```python
import numpy as np

def factorize(n):                       # ascending radices: the order in the chain
    radices = []
    for r in (2, 3, 5):
        while n % r == 0:
            radices.append(r)
            n //= r
    return radices

def digit_reverse_perm(radices):
    n = int(np.prod(radices))
    mult, tmp = [], n
    for r in radices:
        tmp //= r
        mult.append(tmp)
    mult_rev, tmp = [], n
    for r in radices[::-1]:
        tmp //= r
        mult_rev.append(tmp)
    perm = np.empty(n, dtype=np.int64)
    for idx in range(n):
        digits, t = [], idx
        for m in mult:
            digits.append(t // m)
            t %= m
        perm[idx] = sum(m * d for m, d in zip(mult_rev, digits[::-1]))
    return perm

def natural_order(out_frame, n):
    return np.asarray(out_frame)[digit_reverse_perm(factorize(n)[::-1])]
```

`natural_order(frame, n)` is equal to `np.fft.fft(x) / n` within the
quantization error.

## 2.7 Latency

The first output of a frame needs the last input of that frame (SDF,
decimation in frequency). The latency is thus about one frame plus the
pipeline depth of the active and bypassed stages. Values measured in GHDL
with `G_PIPELINE = true`, `i_valid = 1` and `i_ready = 1`:

| N | CONFIG_SEL | First input to first output (cycles) | Last input of frame to first output (cycles) |
|---:|---:|---:|---:|
| 12 | 0 | 52 | 41 |
| 60 | 4 | 114 | 55 |
| 300 | 15 | 368 | 69 |
| 1536 | 37 | 1645 | 110 |
| 3240 | 52 | 3349 | 110 |

After the first output, the IP gives one output per cycle. It does not stop
between frames while the input continues.

## 2.8 Frame markers

- **`o_last`**: an output counter counts beats modulo N of the active
  configuration. `o_last = 1` on beat N - 1 of each frame.
- **`i_last`**: an input counter counts beats modulo N. On each accepted
  beat, the IP compares `i_last` with "this is beat N - 1". A difference sets
  `STATUS.FRAMING_ERR`. The IP does not use `i_last` for anything else: it does
  not resynchronize the counters and does not drop samples.
- A commit sets both counters to 0.

## 2.9 Programming sequence

The IP must contain only whole frames when a commit starts. A partial frame
stays in the SDF delay lines and never comes out, so `IN_FLIGHT` never gets
to 0 and the commit does not end. To recover, write `0x8` (`CANCEL`) to
`CTRL`. This cancels the commit and opens the input. Then send the rest of the
frame and commit again.

**To select a new FFT size:**

1. Make sure that the source sent only whole frames of the old size.
2. Write the new index to `CONFIG_SEL` (0x0C).
3. Write `0x1` to `CTRL` (0x04) for the forward FFT, or `0x5` for the
   inverse FFT.
4. Read `STATUS` (0x08) until bit 0 (`BUSY`) is 0. The input stays closed
   until the IP has sent all outputs, so the sink must continue to accept
   output beats.
5. Optional: read `FFT_SIZE` (0x18) and make sure that it shows the new N.
6. Send frames of exactly N samples. Set `i_last` on sample N - 1 of each
   frame.
7. Receive N output beats per frame. Reorder them with `natural_order()`
   ([section 2.6](#26-output-order-digit-reversal)).

After reset, the active size is N = 12 (`CONFIG_SEL = 0`).

**To check the stream:**

1. Read `IN_FLIGHT` (0x14). After the last output of the last frame it must
   be 0.
2. Read `STATUS.FRAMING_ERR`. If it is 1, the source framing was wrong.
   Write `0x2` to `CTRL` to clear it.

PYNQ example (configuration part). `hw/mr_fft.ipynb` maps the IP at
`0x4000_0000`:

```python
from pynq import MMIO
mmio = MMIO(0x4000_0000, 0x1000)

mmio.write(0x0C, sel)            # CONFIG_SEL
mmio.write(0x04, 0x1)            # CTRL.COMMIT
while mmio.read(0x08) & 0x1:     # STATUS.BUSY
    pass
assert mmio.read(0x18) == n      # FFT_SIZE
# then one DMA transfer of n beats in each direction
```

## 2.10 Inverse FFT

Set `CTRL.IFFT` with the commit (write `0x5` to `CTRL`). The top then swaps
the real and imaginary parts of each sample at the chain input and at the
scaler output (the swap method):

```
x = swap( FFT( swap(X) ) ) / N        swap(a + jb) = b + ja
```

The result has the usual inverse-DFT scale
`x[n] = (1/N) sum X[k] exp(+j*2*pi*n*k/N)`. The datapath, the latency and the
throughput are the same as for the forward FFT. The output is also in
digit-reversed order, so reorder it with `natural_order()`
([section 2.6](#26-output-order-digit-reversal)). `STATUS.IFFT` shows the
active direction. The swap uses only multiplexers, so the IFFT results are
bit-exact with the forward results of the swapped input.
