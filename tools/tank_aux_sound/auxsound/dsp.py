"""Small DSP pieces shared by the auxiliary sources.

C++ mapping:
  BandNoiseBank -> FBandNoiseBank: 29 fixed 1/3-octave band-pass filters
                   (two biquads each) fed by one white noise per source; the
                   per-band gains are set once per 256-sample block and
                   ramped linearly inside the block.
  osc_bank      -> FOscBank: phase accumulators, amplitude ramped per block.
  place_pulses  -> FOverlapAdd: half-sine force pulses at fractional times.
"""
from __future__ import annotations

import math

import numpy as np
from scipy.signal import butter, lfilter, lfilter_zi, sosfilt, sosfreqz

from .params import BLOCK, FS

THIRD_OCT = 1000.0 * 2.0 ** (np.arange(-16, 13) / 3.0)        # 25 Hz ... 16 kHz, 29 bands
EDGE = 2.0 ** (1 / 6)


def _band_sos():
    sos, unit = [], []
    for fc in THIRD_OCT:
        lo, hi = fc / EDGE, min(fc * EDGE, 0.95 * FS / 2)
        s = butter(2, [lo, hi], btype="band", fs=FS, output="sos")
        w, h = sosfreqz(s, worN=1 << 15, fs=FS)
        # power out for unit-variance white noise in (one-sided PSD 2/FS per Hz)
        unit.append(float(np.sum(np.abs(h) ** 2) * (w[1] - w[0]) * 2.0 / FS))
        sos.append(s)
    return sos, np.array(unit)


BAND_SOS, BAND_UNIT = _band_sos()


def block_ramp(values_per_block, n):
    """Block-rate values -> per-sample linear ramp (value i is reached at the
    end of block i; block 0 starts at value 0's level)."""
    v = np.asarray(values_per_block, float)
    nb = v.shape[-1]
    t_blk = (np.arange(nb) + 1) * BLOCK - 1
    t = np.arange(n)
    if v.ndim == 1:
        return np.interp(t, t_blk, v)
    return np.stack([np.interp(t, t_blk, row) for row in v])


class BandNoiseBank:
    """White noise -> 29 one-third-octave bands -> weighted sum.
    gains_pa2: (29, n_blocks) band powers (Pa^2 at 1 m) per block."""

    def __init__(self, seed):
        self.rng = np.random.default_rng(seed)

    def render(self, band_power, n, chunk=1 << 16):
        g = np.sqrt(np.maximum(band_power, 0.0) / BAND_UNIT[:, None])     # (29, nb)
        out = np.zeros(n)
        zis = [np.zeros((s.shape[0], 2)) for s in BAND_SOS]
        for c0 in range(0, n, chunk):
            c1 = min(n, c0 + chunk)
            x = self.rng.standard_normal(c1 - c0)
            gb = _ramp_slice(g, c0, c1)
            for i, s in enumerate(BAND_SOS):
                y, zis[i] = sosfilt(s, x, zi=zis[i])
                out[c0:c1] += y * gb[i]
        return out


def _ramp_slice(g, c0, c1):
    nb = g.shape[1]
    t_blk = (np.arange(nb) + 1) * BLOCK - 1
    t = np.arange(c0, c1)
    return np.stack([np.interp(t, t_blk, row) for row in g])


def log_parabola_bands(total_power, f_peak, curv_db_per_oct2):
    """Split a total power over the 29 bands with a log-parabola shape
    (dB = -curv * log2(f/f_peak)^2). total_power, f_peak: arrays (nb,)."""
    total_power = np.atleast_1d(total_power)
    f_peak = np.maximum(np.atleast_1d(f_peak), 1.0)
    oc = np.log2(THIRD_OCT[:, None] / f_peak[None, :])
    w = 10 ** (-curv_db_per_oct2 * oc ** 2 / 10)
    w /= w.sum(axis=0, keepdims=True)
    return w * total_power[None, :]


def band_db_shelf(lf_db, hf_db, f_lo=300.0, f_hi=4000.0):
    """Per-band attenuation (linear power factor) rising in log f from lf to hf."""
    x = np.clip(np.log(THIRD_OCT / f_lo) / math.log(f_hi / f_lo), 0, 1)
    return 10 ** (-(lf_db + (hf_db - lf_db) * x) / 10)


def db_at(f, lf_db, hf_db, f_lo=300.0, f_hi=4000.0):
    x = np.clip(np.log(np.maximum(f, 1.0) / f_lo) / math.log(f_hi / f_lo), 0, 1)
    return 10 ** (-(lf_db + (hf_db - lf_db) * x) / 20)          # amplitude factor


def osc_bank(phase, amps, orders, jitter=None):
    """sum_k amps[k](t) * cos(orders[k] * phase(t) + jitter_k(t))."""
    out = np.zeros_like(phase)
    for k, a in enumerate(amps):
        ph = orders[k] * phase
        if jitter is not None:
            ph = ph + jitter[k]
        out += a * np.cos(ph)
    return out


def lowpass_noise(rng, n, fc, k=1):
    """k independent unit-rms noises low-passed at fc (1st order, twice)."""
    a = math.exp(-2 * math.pi * fc / FS)
    x = rng.standard_normal((k, n))
    y = lfilter([1 - a], [1, -a], x, axis=1)
    y = lfilter([1 - a], [1, -a], y, axis=1)
    y /= np.maximum(y.std(axis=1, keepdims=True), 1e-12)
    return y


def place_pulses(n, times, amps, durs):
    """Half-sine force pulses (N) starting at fractional sample times."""
    out = np.zeros(n)
    for t0, a, d in zip(times, amps, durs):
        L = max(int(math.ceil(d * FS)) + 2, 3)
        s0 = t0 * FS
        i0 = int(math.floor(s0))
        if i0 >= n:
            continue
        tt = (np.arange(L) + i0 - s0) / FS
        w = np.where((tt >= 0) & (tt <= d), np.sin(np.pi * np.clip(tt / d, 0, 1)), 0.0)
        i1 = min(n, i0 + L)
        out[max(i0, 0):i1] += a * w[max(0, -i0):i1 - i0]
    return out


def crossings(phase_turns):
    """Fractional sample times (s) where a monotone-ish phase (in counts)
    crosses an integer. Works in both directions."""
    p = np.asarray(phase_turns)
    f = np.floor(p)
    idx = np.nonzero(f[1:] != f[:-1])[0]
    if len(idx) == 0:
        return np.zeros(0), np.zeros(0)
    a, b = p[idx], p[idx + 1]
    target = np.where(b > a, np.floor(b), np.floor(a))
    frac = np.clip((target - a) / np.where(b != a, b - a, 1), 0, 1)
    return (idx + frac) / FS, np.sign(b - a)


def onepole_lp(x, fc):
    a = math.exp(-2 * math.pi * fc / FS)
    return lfilter([1 - a], [1, -a], x)


def highpass(x, fc, order=2):
    from scipy.signal import butter as _b
    s = _b(order, fc, btype="high", fs=FS, output="sos")
    return sosfilt(s, x)


def bandpass(x, lo, hi, order=2):
    s = butter(order, [lo, min(hi, 0.45 * FS)], btype="band", fs=FS, output="sos")
    return sosfilt(s, x)
