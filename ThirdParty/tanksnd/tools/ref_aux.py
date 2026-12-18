"""Python reference renders for the auxiliary-unit port.

    python3 tools/ref_aux.py [scene ...]          -> tests/ref/aux_<scene>.json
    python3 tools/ref_aux.py --scatter [scene ...] also renders seeds 1, 2, 3
                                                    (self-scatter -> tolerances)

Runs auxsound (tank_aux_sound, read only) the way scenarios.run_scene does
(same inputs, same default seeds 11 / 21 / 31) and stores:
  - per source (pressure at 1 m): RMS and third-octave levels,
  - traces every 48 samples: fan speed and clutch slip power per side,
    the 9 traverse mechanics outputs,
  - generator relay switching samples,
  - RMS of every modal-bank drive point (Bank.respond is wrapped),
  - with --scatter: the same source statistics for three other seed sets.
"""
import os
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parents[1]
AX = Path(os.environ.get("TANKSND_PY_ROOT", "/mnt/project-files")) / "tank_aux_sound"
sys.path.insert(0, str(AX))
sys.path.insert(0, str(HERE / "tools"))

from auxsound import fan, generator, smoke_fan, turret  # noqa: E402
from auxsound import modal  # noqa: E402
from auxsound.params import FS  # noqa: E402
import scenarios as SCN  # noqa: E402
from sigstats import stats  # noqa: E402

OUT = HERE / "tests" / "ref"
DEC = 48
RPM = 2 * math.pi / 60
FORCES = {}
_orig = modal.Bank.respond


def _respond(self, inputs, out_len, groups=None):
    for k, v in inputs.items():
        if np.ndim(v) == 1:
            FORCES[f"{self.name}/{k}"] = float(np.sqrt(np.mean(np.asarray(v, float)[:out_len] ** 2)))
    return _orig(self, inputs, out_len, groups=groups)


modal.Bank.respond = _respond


def run(kind, a, seeds=(11, 21, 31, 41)):
    rpm = np.asarray(a["rpm"], float)
    n = len(rpm)
    src, tr, relay = {}, {}, []
    if kind in ("fan", "all"):
        s, info = fan.render(rpm * RPM, a.get("stage", 1), a.get("clutch", (None, None)), seed=seeds[0])
        src.update(s)
        for i in range(2):
            tr[f"side_w{i}"] = info["_side_w"][i][::DEC]
            tr[f"slip{i}"] = info["_slip"][i][::DEC]
    if kind in ("turret", "all"):
        man = np.full(n, float(a.get("manual", 0)))
        s, sim = turret.render(rpm * RPM, SCN.smooth(a["pedal"], 0.05), man, a.get("hand", np.zeros(n)),
                               a.get("events", ()), seed=seeds[1])
        src.update(s)
        for k in ("th_t", "w_t", "th_w", "w_w", "p", "q_relief", "T_c", "e", "T_drive"):
            tr[k] = sim[k][::DEC]
    if kind in ("gen", "all"):
        s, info = generator.render(rpm * RPM, seed=seeds[2])
        src.update(s)
        relay = [int(round(t * FS)) for t in info["relay_click_times_s"]]
    if kind == "smoke":                     # 2026-12-18: turret smoke extractor (turret at 0 deg)
        s, info = smoke_fan.render(a["switch"], 0.0, seed=seeds[3])
        src.update(s)
        nrev, _ = smoke_fan._rotor(np.asarray(a["switch"], float))
        tr["smoke_nrev"] = nrev[::DEC]
    return src, tr, relay


def main():
    args = sys.argv[1:]
    scatter = "--scatter" in args
    sel = [x for x in args if not x.startswith("--")]
    S = SCN.scene_list()
    OUT.mkdir(parents=True, exist_ok=True)
    for name, (kind, a, _) in S.items():
        if sel and name not in sel:
            continue
        FORCES.clear()
        src, tr, relay = run(kind, a)
        out = {"scene": name, "kind": kind,
               "sources": {k: stats(v) for k, v in src.items() if np.any(v != 0)},
               "silent": [k for k, v in src.items() if not np.any(v != 0)],
               "traces": {k: [float(x) for x in v] for k, v in tr.items()},
               "relay": relay, "forces": dict(FORCES)}
        if scatter:
            out["scatter"] = []
            for j in (1, 2, 3):
                s2, _, _ = run(kind, a, (11 + 1000 * j, 21 + 1000 * j, 31 + 1000 * j, 41 + 1000 * j))
                out["scatter"].append({k: stats(v) for k, v in s2.items() if np.any(v != 0)})
        p = OUT / f"aux_{name}.json"
        p.write_text(json.dumps(out), encoding="utf-8")
        print(name, "->", p.name, {k: round(v["rms_db"], 1) for k, v in out["sources"].items()}, flush=True)


if __name__ == "__main__":
    main()
