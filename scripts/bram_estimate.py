#!/usr/bin/env python3
"""Block RAM estimate of the mr_fft IP with a model of Vivado's default
memory mapping on 7-series (RAMB36E1 / RAMB18E1).

Mapping model (sources in docs/ip/implementation.md, section 7.4):
  1. The depth D is rounded up to the next power of two P. Vivado does not
     handle non-power-of-2 depths optimally (UG906, "Optimizing RAMB
     Utilization when Memory Depth is not a Power of 2": a 40K x 36 memory
     is mapped as 64K deep and uses 72 block RAMs; 40 after a manual split).
  2. Default decomposition is side by side over the width, with one primitive
     aspect ratio whose depth covers P, and no address decode over the depth
     (UG901 RAM_DECOMP: "2K x 36 as two 2K x 18 block RAMs arranged side by
     side"; RAM_DECOMP = "power" would stack over the depth instead).
  3. Primitive shapes (UG953): RAMB36E1 32Kx1, 16Kx2, 8Kx4, 4Kx9, 2Kx18,
     1Kx36 (true dual port), 512x72 (simple dual port), two RAMB36 cascade to
     64Kx1. RAMB18E1 16Kx1 ... 1Kx18, 512x36 (simple dual port).
  4. A memory that fits one RAMB18 shape (P x W <= 18 Kb) uses one RAMB18;
     otherwise RAMB36 primitives are used.
  5. rom_style/ram_style "distributed" never uses block RAM. "auto" ROMs:
     the old build put a 337 x 36 ROM in block RAM and a 104 x 36 ROM in LUTs
     (observed, the exact Vivado threshold is not documented); the model uses
     a threshold of 8192 bits between those two points.

The model is calibrated on hw/mr_fft_top_utilization_placed.rpt: for the
memories of that build (source of commit e327fa3) it must give exactly
29 RAMB36 + 10 RAMB18 (34 tiles). The script checks this.

The current RTL splits a block ROM whose depth is not a power of two into a
2^k part and the rest when that needs fewer block RAMs (f_split in
rtl/src/twiddle_rom.vhd, the fix that UG906 suggests); rtl_split() below is
its mirror. --nosplit shows the current RTL without that split.

Run: .venv/bin/python scripts/bram_estimate.py [--nosplit] [--quiet]
"""
import argparse
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'model'))
import mr_fft_ip as ip                                    # noqa: E402
from mixed_radix_fft_fxp import supported_fft_sizes        # noqa: E402

WORD = 36                     # complex word: re & im, 2 x 18 bits
AUTO_ROM_BRAM_BITS = 8192     # "auto" ROM threshold (between 104x36 LUT and 337x36 BRAM)
CAP = [0] * 5 + [1] * 3 + [2] * 3

# (depth, width) per primitive; RAMB36 64K x 1 is two cascaded RAMB36
RAMB36_SHAPES = [(512, 72), (1024, 36), (2048, 18), (4096, 9), (8192, 4),
                 (16384, 2), (32768, 1), (65536, 1)]
RAMB18_SHAPES = [(512, 36), (1024, 18), (2048, 9), (4096, 4), (8192, 2), (16384, 1)]


def pow2(d):
    return 1 << max(0, math.ceil(math.log2(d)))


def map_memory(depth, width=WORD):
    """(RAMB36, RAMB18, shape text) for one memory, default Vivado mapping."""
    p = pow2(depth)
    for d, w in RAMB18_SHAPES:            # rule 4: one RAMB18 when it fits
        if p <= d and width <= w:
            return 0, 1, f'1 x RAMB18 ({d}x{w})'
    for d, w in RAMB36_SHAPES:            # rules 1-3: depth P, side by side
        if p <= d:
            cols = math.ceil(width / w)
            per = 2 if d == 65536 else 1
            return cols * per, 0, f'{cols} x ({d}x{w})' + (' cascaded' if per == 2 else '')
    raise ValueError(f'depth {depth} too large')


def half_tiles(depth):
    """Cost in half tiles (RAMB18 = 1, RAMB36 = 2), as f_half_tiles in RTL."""
    a, b, _ = map_memory(depth)
    return 2 * a + b


def rtl_split(depth, style):
    """Split point S of the RTL (f_split in twiddle_rom.vhd), 0 = no split."""
    if style != 'block' or depth <= 512:
        return 0
    s = 1
    while s * 2 < depth:
        s *= 2
    if s * 2 == depth:
        return 0
    return s if half_tiles(s) + half_tiles(depth - s) < half_tiles(depth) else 0


def bound(n):
    return n // 8 if n % 4 == 0 else (n // 4 if n % 2 == 0 else (n - 1) // 2)


def slot_sizes(slot, r22):
    """(radix, sub-size, rot_mode) of every config at a slot (None = bypass)."""
    out = []
    for n in supported_fft_sizes():
        ra = ip.placement(n, r22)
        md = ip.rot_modes(ra, r22)
        if ra[slot] < 2:
            out.append(None)
            continue
        size = 1
        for t in range(slot, ip.NUM_SLOTS):
            size *= ra[t]
        out.append((ra[slot], size, md[slot]))
    return out


def rom_words_old(slot):
    """hw build (e327fa3): one octant block per config entry (53 entries,
    repeated sizes and bypass entries included), placement without r22."""
    return sum(bound(c[1] if c else 1) + 1 for c in slot_sizes(slot, False))


def rom_words_now(slot):
    """current RTL: grouped master tables (f_grp_len), radix-2^2 modes."""
    cfgs = slot_sizes(slot, True)
    if any(c and c[2] == 'trivial' for c in cfgs):
        return 0
    ns = {(2 * c[1] if c[2] == 'deferred' else c[1]) for c in cfgs if c}
    ns |= {1}                                   # bypass entries (size 1)
    masters = [m for m in ns if not any(m != k and k % m == 0 for k in ns)]
    return sum(math.lcm(m, 4) // 8 + 1 for m in masters)


def inventory(version, split=True):
    """List of (name, depth, style) of all block-capable memories."""
    r22 = version == 'now'
    split = split and version == 'now'
    mems = []
    for s in range(ip.NUM_SLOTS):
        cfgs = [c for c in slot_sizes(s, r22) if c]
        r, size, _ = max(cfgs, key=lambda c: c[1])
        delay = size // r
        rmax = {0: 2, 1: 3, 2: 5}[CAP[s]]
        style = 'block' if delay >= 128 else 'distributed'
        for i in range(rmax - 1):
            mems.append((f'slot {s} delay FIFO {i}', delay, style))
        if CAP[s]:
            for i in range(rmax):
                mems.append((f'slot {s} result FIFO {i}', delay + 3 + 2, style))
        if s < ip.NUM_SLOTS - 1 or delay > 1:
            words = rom_words_now(s) if r22 else rom_words_old(s)
            if delay > 1 and words:
                style = 'block' if CAP[s] != 2 else 'auto'
                cut = rtl_split(words, style) if split else 0
                if cut:
                    mems.append((f'slot {s} twiddle ROM lo', cut, style))
                    mems.append((f'slot {s} twiddle ROM hi', words - cut, style))
                else:
                    mems.append((f'slot {s} twiddle ROM', words, style))
    return mems


def estimate(mems):
    rows, b36, b18 = [], 0, 0
    for name, depth, style in mems:
        if style == 'distributed' or (style == 'auto' and depth * WORD < AUTO_ROM_BRAM_BITS):
            rows.append((name, depth, style, 0, 0, 'LUT'))
            continue
        a, b, shape = map_memory(depth)
        rows.append((name, depth, style, a, b, shape))
        b36 += a
        b18 += b
    return rows, b36, b18


def report(title, mems, show=True):
    rows, b36, b18 = estimate(mems)
    if show:
        print(f'\n{title}')
        print(f'{"memory":28s} {"depth":>6s} {"P":>6s} {"RAMB36":>6s} {"RAMB18":>6s}  shape')
        for name, depth, style, a, b, shape in rows:
            if a or b:
                print(f'{name:28s} {depth:6d} {pow2(depth):6d} {a:6d} {b:6d}  {shape}')
    tiles = b36 + b18 / 2
    print(f'{title}: {b36} RAMB36 + {b18} RAMB18 = {tiles:g} tiles')
    return b36, b18


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--nosplit', action='store_true')
    ap.add_argument('--quiet', action='store_true')
    a = ap.parse_args()

    # UG906 cross-check: 40K x 36 -> 72 block RAMs by default
    assert map_memory(40 * 1024)[0] == 72
    old = report('hw build (e327fa3), model', inventory('old'), show=not a.quiet)
    assert old == (29, 10), f'calibration failed: {old} != (29, 10) of the placed report'
    print('calibration OK: equals hw/mr_fft_top_utilization_placed.rpt (29 RAMB36 + 10 RAMB18)')
    report('current RTL (power-of-two ROM split)', inventory('now'), show=not a.quiet)
    if a.nosplit:
        report('current RTL without the ROM split', inventory('now', split=False),
               show=not a.quiet)


if __name__ == '__main__':
    main()
