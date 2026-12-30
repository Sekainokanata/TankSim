"""Statistics used to compare the C++ output with the Python prototypes:
RMS level and third-octave band levels (25 Hz - 16 kHz) of a mono signal."""
import numpy as np

FS = 48000
THIRD = 1000.0 * 2.0 ** (np.arange(-16, 13) / 3.0)          # 25 Hz ... 16 kHz, 29 bands


def db(x):
    return float(10 * np.log10(np.maximum(x, 1e-30) / 4e-10))   # re 20 uPa (power)


def stats(sig):
    sig = np.asarray(sig, float)
    out = {"rms_db": db((sig ** 2).mean()), "n": len(sig)}
    if len(sig) < 1024:
        out["bands_db"] = [None] * len(THIRD)
        return out
    spec = np.abs(np.fft.rfft(sig)) ** 2
    fr = np.fft.rfftfreq(len(sig), 1 / FS)
    tot = (sig ** 2).mean()
    norm = spec.sum()
    bands = []
    for fc in THIRD:
        lo, hi = fc / 2 ** (1 / 6), fc * 2 ** (1 / 6)
        p = spec[(fr >= lo) & (fr < hi)].sum() / norm * tot if norm > 0 else 0.0
        bands.append(db(p))
    out["bands_db"] = bands
    return out


def compare(ref, got, tol_rms, tol_band, band_window_db=25.0, quiet=(0.0, 0.0)):
    """Returns (ok, rms_diff, worst_band_diff, worst_band_fc).
    quiet = (dB under the loudest band, extra dB): bands further down than the first get the second more."""
    d = got["rms_db"] - ref["rms_db"]
    rb, gb = ref["bands_db"], got["bands_db"]
    worst, wfc, fine = 0.0, None, True
    if rb[0] is not None and gb[0] is not None:
        top = max(rb)
        for fc, a, b in zip(THIRD, rb, gb):
            if a < top - band_window_db:
                continue
            if abs(b - a) > abs(worst):
                worst, wfc = b - a, fc
            fine &= abs(b - a) <= tol_band + (quiet[1] if a < top - quiet[0] else 0.0)
    ok = abs(d) <= tol_rms and fine
    return ok, d, worst, wfc
