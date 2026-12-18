"""Python reference for tests/test_interior.cpp.

    python3 tools/ref_interior.py      -> tests/ref/interior/ (about 9 MB)

A small bank in the format of tools/bake_interior.py (5 sources, crew driver, states closed
and open, the headset filter) and the ear signals that isound.render.render_positions makes
from it (linear convolution of each signal with the 65536-tap impulse response, here with the
float32 values as stored), for these scenes:
  base       5 sources, LCG noise, hatches closed
  fade       the same, setState(open) before block 100: the fade starts at sample
             4096 * (ceil(100 / 16) + 1) = 32768 and lasts 0.3 s (14400 samples):
             y = (1 - w) y_closed + w y_open, w = clip((t - 32768) / 14400, 0, 1)
  gaps       engine_block only in blocks 0-29 and from block 360 (idle and wake up)
  headset    base through isound.render.headset's filter (no hiss)
  crew       base, setCrew(commander) before block 100 (2026-12-18): the same fade as "fade",
             y = (1 - w) y_driver + w y_commander (both hatches closed)
Outputs are float32 [n][2] in y_<scene>.f32.
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE / "tools"))
import bake_interior as BI          # noqa: E402

OUT = HERE / "tests" / "ref" / "interior"
NAMES = ["gearbox_case", "arm2_L", "track_wheels_mid_L", "engine_block", "loader_hatch_aperture"]
N = 256 * 400


def lcg_noise(n, seed):
    M = (1 << 64) - 1
    s = seed & M
    out = np.empty(n)
    for i in range(n):
        s = (s * 6364136223846793005 + 1442695040888963407) & M
        out[i] = (s >> 11) / float(1 << 53) * 2.0 - 1.0
    return out


def conv(x, h):
    L = 1 << int(math.ceil(math.log2(len(x) + len(h))))
    return np.fft.irfft(np.fft.rfft(x, L) * np.fft.rfft(h, L), L)[:len(x)]


def ears_out(sig, irs):
    """sig: {rep index: x}, irs: [rep][ear][taps] -> (N, 2)."""
    y = np.zeros((N, 2))
    for i, x in sig.items():
        for e in range(2):
            y[:, e] += conv(x, irs[i, e].astype(float))
    return y


def main():
    PA, R, S, P = BI.isound()
    OUT.mkdir(parents=True, exist_ok=True)
    srcs = BI.source_list()
    reps = [r for r in BI.representatives(srcs, own=True) if r.id in NAMES]
    reps.sort(key=lambda r: NAMES.index(r.id))
    assert len(reps) == len(NAMES), [r.id for r in reps]
    ear_sets = BI.ears_of(["driver", "commander"])
    irs = {}
    files = {}
    for crew in ("driver", "commander"):
        ears = ear_sets[crew]
        for st in ("closed", "open"):
            I = PA.Interior(BI.STATES[st])
            buf = np.zeros((len(reps), 2, PA.NFFT), np.float32)
            for i, rep in enumerate(reps):
                for e, pe in enumerate(ears):
                    buf[i, e] = BI.ir(I, rep, BI.STATES[st], pe)
            buf.astype("<f4").tofile(OUT / f"ir_{crew}_{st}.f32")
            files[f"{crew}/{st}"] = f"ir_{crew}_{st}.f32"
            irs[st if crew == "driver" else crew + "_" + st] = buf
    h, hs = BI.headset_block()
    h = h.astype(np.float32)
    h.astype("<f4").tofile(OUT / "headset.f32")
    hs["file"] = "headset.f32"
    idx = {"about": "test bank (tools/ref_interior.py), format of tools/bake_interior.py", "fs": 48000,
           "taps": int(PA.NFFT), "crew": ["driver", "commander"], "states": {s: BI.STATES[s] for s in ("closed", "open")},
           "reps": [r.json() for r in reps], "source_to_rep": {r.id: r.id for r in reps}, "files": files,
           "headset": hs}
    (OUT / "index.json").write_text(json.dumps(idx, ensure_ascii=False, indent=1), encoding="utf-8")
    seeds = [11, 12, 13, 14, 15]
    gains = [1.0, 30.0, 3.0, 1.0, 10.0]           # the signals are Pa*m / N / Pa: any scale will do
    sig = {i: gains[i] * lcg_noise(N, seeds[i]) for i in range(len(reps))}
    scenes = {}
    yc = ears_out(sig, irs["closed"])
    yo = ears_out(sig, irs["open"])
    t = np.arange(N)
    w = np.clip((t - 32768) / 14400, 0, 1)[:, None]
    yf = (1 - w) * yc + w * yo
    g = np.zeros(N)
    x = sig[3].copy()
    x[30 * 256:360 * 256] = 0.0
    yg = ears_out({3: x}, irs["closed"])
    yh = np.stack([conv(yc[:, e], h.astype(float)) for e in range(2)], 1)
    ycc = ears_out(sig, irs["commander_closed"])
    ycr = (1 - w) * yc + w * ycc
    for name, y in (("base", yc), ("fade", yf), ("gaps", yg), ("headset", yh), ("crew", ycr)):
        y.astype("<f4").tofile(OUT / f"y_{name}.f32")
        scenes[name] = {"file": f"y_{name}.f32", "rms": [float(np.sqrt(np.mean(y[:, e] ** 2))) for e in range(2)]}
    meta = {"n": N, "seeds": seeds, "gains": gains, "reps": NAMES, "fade": {"state_call_block": 100,
            "start_sample": 32768, "length_samples": 14400},
            "crew": {"crew_call_block": 100, "from": "driver", "to": "commander"}, "gaps_rep": 3, "gaps_silent_blocks": [30, 360],
            "scenes": scenes}
    (OUT / "scenes.json").write_text(json.dumps(meta, indent=1), encoding="utf-8")
    print(json.dumps(meta, indent=1))


if __name__ == "__main__":
    main()
