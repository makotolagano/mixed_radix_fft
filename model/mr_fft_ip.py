"""Bit-exact model of the full mr_fft IP chain (mr_fft_top datapath).

One place for the chain construction rules, so that the golden-vector
generator (chain_ref.py), the SQNR study (sqnr_ip.py) and the board helpers
use the same model as the RTL:

  * slot placement (mirror of f_slot_configs in rtl/src/mr_fft_pkg.vhd),
    optionally with radix-2^2 pairs on slots (0,1), (2,3), (4,5)
  * scaling schedule per stage: 'fixed' (ceil(log2(r))) or 'balanced'
    (mirror of f_shift_schedule in mr_fft_pkg.vhd)
  * rotation mode per stage: 'normal', 'trivial' (first stage of a radix-2^2
    pair) or 'deferred' (second stage of a pair)
  * final scaler with the quantized s4.21 constant round(2^21 * 2^shift / N)

The RTL defaults are c_use_r22 = true and c_balanced_scaling = true in
mr_fft_pkg.vhd; DEFAULT_R22 and DEFAULT_SCALING below must agree with them.
"""
from mixed_radix_fft_fxp import (MixedRadix_FinalScaler_FXP,
                                 MixedRadix_SDF_stage_counter_ctrl_FXP)

DEFAULT_R22 = True
DEFAULT_SCALING = 'balanced'

NUM_R2_SLOTS, NUM_R23_SLOTS, NUM_R235_SLOTS = 5, 3, 3
NUM_SLOTS = NUM_R2_SLOTS + NUM_R23_SLOTS + NUM_R235_SLOTS
R22_PAIR_SLOTS = 6          # slots 0..5 form the pairs (0,1), (2,3), (4,5)
SCALE_FRAC = 21             # c_scale_frac


def count_factor(n, p):
    c = 0
    while n % p == 0:
        n //= p
        c += 1
    return c


def factorize_ascending(n):
    radices, rem = [], n
    for r in (2, 3, 5):
        while rem % r == 0:
            radices.append(r)
            rem //= r
    if rem != 1:
        raise ValueError(f'N={n} is not 2^a*3^b*5^c')
    return radices


def placement(n, r22=DEFAULT_R22):
    """Radix per slot (1 = bypass), mirror of f_slot_configs."""
    ra = [1] * NUM_SLOTS
    a = count_factor(n, 2)
    if r22 and a < R22_PAIR_SLOTS and a % 2 == 1:
        # odd number of 2s inside the pair region: the single 2 goes to the
        # second slot of the next pair, its first slot is bypassed
        pos2 = list(range(a - 1)) + [a]
    else:
        pos2 = list(range(a))
    for p in pos2:
        ra[p] = 2
    pos = max(pos2) + 1 if pos2 else 0
    pos = max(pos, NUM_R2_SLOTS)
    for _ in range(count_factor(n, 3)):
        ra[pos] = 3
        pos += 1
    pos = max(pos, NUM_R2_SLOTS + NUM_R23_SLOTS)
    for _ in range(count_factor(n, 5)):
        ra[pos] = 5
        pos += 1
    if pos > NUM_SLOTS:
        raise ValueError(f'N={n} does not fit the slots')
    return ra


def rot_modes(ra, r22=DEFAULT_R22):
    """Rotation mode per slot for one placement."""
    modes = ['normal'] * NUM_SLOTS
    if r22:
        for s in range(0, R22_PAIR_SLOTS, 2):
            if ra[s] > 1:
                assert ra[s] == 2 and ra[s + 1] == 2, ra
                modes[s] = 'trivial'
                modes[s + 1] = 'deferred'
    return modes


def shift_schedule(radices, scaling=DEFAULT_SCALING):
    """Per-stage exit shift. 'balanced': greedy, the cumulative gain
    prod(r) / prod(2^s) never exceeds 1 (pure integer rule, mirrored in VHDL)."""
    fixed = {2: 1, 3: 2, 5: 3}
    cands = {2: (1,), 3: (1, 2), 5: (2, 3)}
    prod_r, prod_s, shifts = 1, 1, []
    for r in radices:
        if scaling == 'fixed':
            s = fixed[r]
        elif scaling == 'balanced':
            s = next((c for c in cands[r] if prod_r * r <= prod_s << c), cands[r][-1])
        else:
            raise ValueError(f'unknown scaling: {scaling}')
        prod_r *= r
        prod_s <<= s
        shifts.append(s)
    return shifts


def scale_code(n, scaling=DEFAULT_SCALING):
    total = sum(shift_schedule(factorize_ascending(n), scaling))
    return round(2.0 ** SCALE_FRAC * 2.0 ** total / n), total


def build_chain(n, scaling=DEFAULT_SCALING, r22=DEFAULT_R22, word_int=2, word_frac=16,
                coeff_int=2, coeff_frac=16, internal_frac=22):
    """Active stages (in chain order) and the final scaler for size n."""
    data = f'fxp-s{word_int + word_frac}/{word_frac}'
    coeff = f'fxp-s{coeff_int + coeff_frac}/{coeff_frac}'
    ra = placement(n, r22)
    modes = rot_modes(ra, r22)
    active = [(s, r) for s, r in enumerate(ra) if r > 1]
    radices = [r for _, r in active]
    shifts = shift_schedule(radices, scaling)
    stages, acc, lat_before = [], 1, 0
    for (slot, r), sh in zip(active, shifts):
        size = n // acc
        acc *= r
        # the model stage also counts the lat_before invalid samples of the
        # earlier stages (whole blocks of `size`), so its block parity starts
        # with that offset; the RTL counts valid beats only
        parity0 = (lat_before // size) % 2
        lat_before += (r - 1) * (size // r)
        stages.append(MixedRadix_SDF_stage_counter_ctrl_FXP(
            config=r, stage_index=0, size=size, cfg_delay=size // r,
            dtype=data, coeff_dtype=coeff, preadder_shift_bits=sh,
            overflow='wrap', rounding='half_up', capability=r,
            twiddle_source='octant', twiddle_dtype=coeff,
            preadder_exit_round=True, preadder_internal_frac=internal_frac,
            rot_mode=modes[slot], parity0=parity0))
    scaler = MixedRadix_FinalScaler_FXP(
        size=n, total_shift=sum(shifts), dtype=data, output_dtype=data,
        rounding='half_up', overflow='wrap', quantized_scale_frac=SCALE_FRAC)
    latency = sum((r - 1) * (st.num_of_samples // r) for st, r in zip(stages, radices))
    return stages, scaler, latency


def run_stream(n, samples, **kw):
    """Run a sample stream through a fresh chain; returns (outputs, latency).
    Output index latency + i belongs to input index i (digit-reversed order
    inside each frame)."""
    stages, scaler, latency = build_chain(n, **kw)
    out = []
    for v in samples:
        for st in stages:
            v = st.calculate(v)
        out.append(scaler.scale_sample(v))
    return out, latency


def digit_reverse_perm(n, r22=DEFAULT_R22):
    """Natural order: bins = frame[perm] (frame in output order)."""
    radices = factorize_ascending(n)[::-1]
    mult, tmp = [], n
    for r in radices:
        tmp //= r
        mult.append(tmp)
    mult_rev, tmp = [], n
    for r in radices[::-1]:
        tmp //= r
        mult_rev.append(tmp)
    perm = []
    for idx in range(n):
        digits, t = [], idx
        for m in mult:
            digits.append(t // m)
            t %= m
        perm.append(sum(m * d for m, d in zip(mult_rev, digits[::-1])))
    return perm
