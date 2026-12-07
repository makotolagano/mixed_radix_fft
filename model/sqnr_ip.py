"""SQNR of the full IP model (mr_fft_ip.py) for chain variants.

Compares the scaling schedule (fixed / balanced), radix-2^2 pairs (on / off)
and the data word width, with complex white Gaussian noise at -1 dBFS peak
(sigma = 0.225 per component, clipped at +-0.9), the stimulus of the thesis.
The SQNR is a power average over all bins of all frames against
numpy.fft.fft(x) / N in natural order.

Run:  .venv/bin/python model/sqnr_ip.py                         (all variants, all 53 sizes)
      .venv/bin/python model/sqnr_ip.py --sizes 60 3240 --frames 4
      .venv/bin/python model/sqnr_ip.py --variants balanced:r22:16 fixed:nor22:16
Variant syntax: <fixed|balanced>:<r22|nor22>:<frac bits> (data word = 2 + frac bits).
"""
import argparse
import csv
import os
from functools import partial
from multiprocessing import Pool
from pathlib import Path

import numpy as np

import mr_fft_ip as ip
from mixed_radix_fft_fxp import supported_fft_sizes

DEFAULT_VARIANTS = ['fixed:nor22:16', 'fixed:r22:16', 'balanced:nor22:16',
                    'balanced:r22:16', 'balanced:r22:15', 'balanced:r22:14']


def parse_variant(v):
    sc, r, f = v.split(':')
    return dict(scaling=sc, r22=(r == 'r22'), word_frac=int(f), name=v)


def noise_frames(n, frames, frac, seed):
    rng = np.random.default_rng(seed + n)
    x = rng.normal(0, 0.225, (frames, n)) + 1j * rng.normal(0, 0.225, (frames, n))
    x = np.clip(x.real, -0.9, 0.9) + 1j * np.clip(x.imag, -0.9, 0.9)
    q = 2.0 ** frac
    return np.round(x * q) / q


def sqnr_one(n, variant, frames, seed):
    v = parse_variant(variant)
    x = noise_frames(n, frames, v['word_frac'], seed)
    stream = list(x.reshape(-1)) + [0j] * n
    out, lat = ip.run_stream(n, stream, scaling=v['scaling'], r22=v['r22'],
                             word_frac=v['word_frac'], coeff_frac=v['word_frac'])
    y = np.array(out[lat:lat + frames * n]).reshape(frames, n)
    perm = ip.digit_reverse_perm(n)
    ps = pe = 0.0
    for f in range(frames):
        ref = np.fft.fft(x[f]) / n
        err = y[f][perm] - ref
        ps += float(np.sum(np.abs(ref) ** 2))
        pe += float(np.sum(np.abs(err) ** 2))
    return n, variant, 10 * np.log10(ps / pe)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--sizes', type=int, nargs='+', default=None)
    ap.add_argument('--variants', nargs='+', default=DEFAULT_VARIANTS)
    ap.add_argument('--frames', type=int, default=16)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--jobs', type=int, default=0)
    ap.add_argument('--csv', default=str(Path(__file__).parent / 'results' / 'sqnr_ip.csv'))
    a = ap.parse_args()
    sizes = a.sizes or supported_fft_sizes()
    jobs = [(n, v) for v in a.variants for n in sizes]
    nproc = a.jobs or max(1, (os.cpu_count() or 2) - 1)
    with Pool(nproc) as pool:
        res = pool.starmap(partial(sqnr_one, frames=a.frames, seed=a.seed), jobs)
    os.makedirs(os.path.dirname(a.csv), exist_ok=True)
    with open(a.csv, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['size', 'variant', 'sqnr_db'])
        for n, v, s in sorted(res, key=lambda t: (t[1], t[0])):
            w.writerow([n, v, f'{s:.2f}'])
    print(f'{"variant":22s} {"min dB":>7s} {"at N":>6s} {"mean dB":>8s} {"max dB":>7s}')
    for v in a.variants:
        vals = [(s, n) for n, vv, s in res if vv == v]
        mn = min(vals)
        print(f'{v:22s} {mn[0]:7.1f} {mn[1]:6d} {np.mean([s for s, _ in vals]):8.1f} '
              f'{max(vals)[0]:7.1f}')
    print(f'wrote {a.csv}')


if __name__ == '__main__':
    main()
