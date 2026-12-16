"""Compare a UE capture (Saved/EngineSound/ue_capture_<rpm>rpm.wav) with the offline model.

    python sound/compare_capture.py <capture.wav> <rpm> <load>

Both are reduced to the pressure 1 m from the outlets (Pa): level, the firing-frequency
line and the strongest lines, so that the UE run can be checked against the model.
"""
import math
import sys
import wave
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import engine_sound as es  # noqa: E402


def lines(x, fs, rpm):
    n = 1 << int(math.log2(len(x)))
    w = np.hanning(n)
    spec = np.abs(np.fft.rfft(x[:n] * w)) * 2.0 / w.sum()
    f = np.fft.rfftfreq(n, 1.0 / fs)
    db = 20 * np.log10(np.maximum(spec, 1e-12) / 20e-6)
    ff = rpm / 10.0  # firing frequency, 12 per 2 rev
    k = np.argmin(np.abs(f - ff))
    fire = db[max(k - 2, 0):k + 3].max()
    top = np.argsort(db[(f > 20) & (f < 1000)])[::-1]
    fsel = f[(f > 20) & (f < 1000)]
    peaks = []
    for i in top:
        if all(abs(fsel[i] - p) > 8 for p in peaks):
            peaks.append(fsel[i])
        if len(peaks) == 5:
            break
    return fire, sorted(round(p, 1) for p in peaks)


def main():
    path, rpm, load = Path(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3])
    p = es.load_params()
    fs = int(p["output.sample_rate"])
    with wave.open(str(path)) as w:
        ue = np.frombuffer(w.readframes(w.getnframes()), dtype="<i2").astype(float) / 32767.0
    ue = np.arctanh(np.clip(ue, -0.999999, 0.999999)) * p["output.ue_full_scale_pressure"] / p["output.ue_reference_distance"]
    _, p1m, _, _ = es.render(p, lambda t: rpm, load, len(ue) / fs)
    py = np.asarray(p1m)
    for name, x in (("UE capture", ue), ("offline model", py)):
        fire, peaks = lines(x, fs, rpm)
        print(f"{name:14s}: {es.spl(x.tolist()):.1f} dB at 1 m, firing line {rpm/10:.0f} Hz {fire:.1f} dB, "
              f"strongest lines {peaks} Hz")


if __name__ == "__main__":
    main()
