"""The friction contact of the squeal (ThirdParty/tanksnd/src/squeal.cpp) solved a second way: explicit steps 16 times as short,
friction smoothed over 0.2 mm/s instead of stick and slip.  Writes the values that tests/test_squeal.cpp reads.

    python tools/tank_track_sound/track_sound/squeal_check.py [--write]        (about 20 s)
"""
import json
import sys
from pathlib import Path

import numpy as np
from numba import njit

ROOT = Path(__file__).resolve().parents[3]
FS, FINE = 48000, 16


@njit(cache=False)
def solve(f, eta, gain, rad, N, v0, still, fall, seconds):
    dt, w = 1 / (FS * FINE), 2 * np.pi * f
    q, v = np.zeros(len(f)), np.zeros(len(f))
    out = np.zeros(int(seconds * FS))
    for i in range(len(out)):
        for _ in range(FINE):
            x = v0 - (gain * v).sum()
            a = max(abs(x), 1e-6)
            mu = still * (1 - fall * (0.5 * np.exp(-0.138 / a) + 0.5 * np.exp(-6.9 / a)))
            F = N * mu * np.tanh(x / 2e-4)
            v += dt * (gain * F - eta * w * v - w * w * q)
            q += dt * v
        out[i] = (rad * v).sum()
    return out


def main():
    modes = json.loads((ROOT / "ThirdParty" / "tanksnd" / "data" / "track.json").read_text(encoding="utf-8"))["modes"]["link"]
    f, eta = np.array(modes["f_hz"]), np.full(len(modes["f_hz"]), np.mean(modes["eta"]))
    cases = []
    for point, share, count in (("sprocket_window", 1.0, 12), ("guide_tooth_tip", 0.5, 12)):
        g = np.array(modes["gain"][point]) * share
        keep = np.flatnonzero(f < 4000)
        keep = keep[np.argsort(-abs(g[keep]))][:count]
        for N, v0 in ((6e3, 0.03), (2e4, 0.03), (2e4, 0.1), (6e3, 0.3), (1.5e4, 0.5), (2e3, 0.5)):
            x = solve(f[keep], eta[keep], g[keep], np.ones(count), N, v0, 0.5, 1.0, 1.0)[FS // 2:]
            P = abs(np.fft.rfft(x * np.hanning(len(x)))) ** 2
            fr = np.fft.rfftfreq(len(x), 1 / FS)
            rms = float(np.sqrt((x * x).mean()))
            cases.append({"point": point, "f": f[keep].tolist(), "eta": eta[keep].tolist(), "gain": g[keep].tolist(), "N": N, "v0": v0,
                          "rms": rms, "centre": float((P * fr).sum() / P.sum()), "top": float(fr[P.argmax()])})
            print(f"{point:16s} N {N:6.0f} v0 {v0:4.2f}: rms {rms:.2e} m/s, strongest {cases[-1]['top']:5.0f} Hz, centre {cases[-1]['centre']:5.0f} Hz")
    if "--write" in sys.argv:
        p = ROOT / "ThirdParty" / "tanksnd" / "tests" / "ref" / "squeal.json"
        p.write_text(json.dumps({"cases": cases}), encoding="utf-8", newline="\n")
        print("wrote", p)


if __name__ == "__main__":
    main()
