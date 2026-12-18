"""Reference outputs of the deterministic Python building blocks, for the
C++ unit tests (tests/test_core.cpp). Writes tests/ref/core.json."""
import os
import json
import sys
from pathlib import Path

import numpy as np
from scipy.signal import butter, sosfilt, resample_poly, lfilter

HERE = Path(__file__).resolve().parents[1]
TRK = Path(os.environ.get("TANKSND_PY_ROOT", "/mnt/project-files")) / "tank_track_sound"
sys.path.insert(0, str(TRK / "track_sound"))
sys.path.insert(0, str(HERE / "tools" / "_stubs"))
from tsound import core as C  # noqa: E402
from tsound import render as R  # noqa: E402


def L(x):
    return [float(v) for v in np.asarray(x).ravel()]


def main():
    rng = np.random.default_rng(3)
    x = rng.standard_normal(1000)
    ref = {}
    ref["resample_in"] = L(x)
    ref["resample_16"] = L(resample_poly(x, 1, 16))
    ref["resample_8"] = L(resample_poly(x, 1, 8))
    imp = np.zeros(4000); imp[0] = 1.0
    ref["butter"] = {}
    for name, (o, f, bt) in {"band2_300_6000": (2, [300, 6000], "band"), "band2_4000_12000": (2, [4000, 12000], "band"),
                             "low2_2000": (2, 2000, "low"), "high2_30": (2, 30, "high"), "low4_500": (4, 500, "low"),
                             "band2_70_450": (2, [70, 450], "band")}.items():
        sos = butter(o, f, btype=bt, fs=48000, output="sos")
        ref["butter"][name] = L(sosfilt(sos, imp))
    ref["hc"] = {"args": [14.0, 1.0e10, 1.5, 0.5, 1.2], "y": L(C.hc_pulse(14.0, 1.0e10, 1.5, 0.5, 1.2))}
    ref["hc_soil"] = {"args": [26.76 * 0.6, 6.0e6, 1.0, 0.05, 1.3], "y": L(C.hc_pulse(26.76 * 0.6, 6.0e6, 1.0, 0.05, 1.3, t_max=0.15))}
    ref["dip"] = {"args": [4.0, 75.0, 2.5e5 / 3, 7.6e6, 0.075, 0.0015, 0.03], "y": L(C.dip_pulse(4.0, 75.0, 2.5e5 / 3, 7.6e6, 0.075, 0.0015, 0.03))}
    B = R.banks()
    ref["banks"] = {k: [L(p) for p in B[k].pulses] for k in ("sprocket", "idler", "wheel_joint", "top_joint")}
    ref["banks"]["ground_concrete"] = [L(p) for p in R.ground_bank("concrete").pulses]
    ref["banks"]["ground_mud"] = [L(p) for p in R.ground_bank("mud").pulses]
    ref["k_tyre"] = float(B["k_tyre"])
    BD = R.bodies()
    f = np.zeros(3000); f[0] = 1.0; f[700] = -0.5
    ref["modal"] = {}
    for body, pt in (("link", "sprocket_window"), ("wheel", "rim_radial"), ("sprocket", "tooth_tip_tangential"),
                     ("hull", "drive"), ("arm", "tip")):
        ref["modal"][f"{body}/{pt}"] = L(BD[body].respond(f, pt))
    ref["hull_modes"] = {"f": L(BD["hull"].f), "g": L(BD["hull"].gain["drive"]), "rad": L(BD["hull"].rad)}
    ref["arm_modes"] = {"f": L(BD["arm"].f), "g": L(BD["arm"].gain["tip"]), "rad": L(BD["arm"].rad)}
    s = np.cumsum(np.linspace(0.5, 4.0, 48000)) / 48000
    t, ks = C.event_times(s, 0.13, 0.37 * 0.13)
    ref["events"] = {"t": L(t), "k": [int(k) for k in ks]}
    (HERE / "tests" / "ref").mkdir(parents=True, exist_ok=True)
    (HERE / "tests" / "ref" / "core.json").write_text(json.dumps(ref), encoding="utf-8")
    print("ok")


if __name__ == "__main__":
    main()
