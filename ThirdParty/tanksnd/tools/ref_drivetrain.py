"""Python reference renders for the drivetrain port.

    python3 tools/ref_drivetrain.py [01 03 ...]   -> tests/ref/dt_<scenario>.json

Runs dtsound (tank_drivetrain_sound, read only) exactly as scenarios.run does
(simulate with pre-roll, cut at pre - LEAD, sources, drop LEAD) and stores:
  - traces of the chain every 48 samples over the whole simulation
    (same fields as `tanksnd_render drivetrain --raw`), hyd and gear per block,
    the sequencer events (without ratchet ticks) and the ratchet count,
  - per source (pressure at 1 m) over the clip: RMS and third-octave levels,
  - one sample window (4096) of the deterministic sources (final drives),
  - RMS of every force input point (render.DEBUG) over the clip,
  - per mesh, the fraction of time the Kv limiter acts (gears.KV_STATS).
"""
import os
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parents[1]
DT = Path(os.environ.get("TANKSND_PY_ROOT", "/mnt/project-files")) / "tank_drivetrain_sound"
sys.path.insert(0, str(DT))
sys.path.insert(0, str(HERE / "tools"))

from dtsound import gears as GE  # noqa: E402
from dtsound import render as RD  # noqa: E402
from dtsound import scenarios as SC  # noqa: E402
from dtsound.params import FS  # noqa: E402
from dtsound.sequence import BLOCK, simulate  # noqa: E402
from sigstats import stats  # noqa: E402

OUT = HERE / "tests" / "ref"
DEC = 48
WIN = 4096
TRACES = ["w0", "w2", "w3", "w5", "w6", "vx", "wpsi", "T_mc", "T_dog", "T_hL", "T_bL", "T_st1", "T_sync"]


def run(name):
    sc = dict(SC.SCENARIOS[name])
    pre, _ = sc.pop("pre"), sc.pop("note")
    script = SC.shifted(pre, **sc)
    tr, ev = simulate(script)
    out = {"scenario": name, "pre": pre, "lead": SC.LEAD,
           "traces": {k: [float(x) for x in tr[k][::DEC]] for k in TRACES},
           "hyd": [float(x) for x in tr["hyd"][::BLOCK]],
           "gear": [float(x) for x in tr["gear"][::BLOCK]],
           "events": [[float(t), n, float(v)] for t, n, v in ev if n != "ratchet"],
           "ratchet": sum(1 for _, n, _ in ev if n == "ratchet")}
    trc, evc = SC.cut(tr, ev, pre - SC.LEAD)
    RD.DEBUG = {}
    GE.KV_STATS = {}
    p, stems = RD.sources(trc, evc)
    # fraction of the clip where the Kv limiter acts, per mesh: there the C++
    # (causal) limiter can only match statistically, not sample by sample
    out["kv_limited"] = {m: v[0] for m, v in GE.KV_STATS.items()}
    GE.KV_STATS = None
    k = int(SC.LEAD * FS)
    out["sources"] = {}
    for s, x in p.items():
        x = x[k:]
        st = stats(x)
        mid = len(x) // 2
        st["window_start"] = int(mid)
        if s.startswith("final_drive"):
            st["window"] = [float(v) for v in x[mid:mid + WIN]]
        out["sources"][s] = st
    out["forces_rms"] = {key: float(np.sqrt((np.asarray(v, float)[k:] ** 2).mean())) for key, v in RD.DEBUG.items()}
    RD.DEBUG = None
    out["clip_samples"] = int(len(p["gearbox_case"]) - k)
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / f"dt_{name}.json").write_text(json.dumps(out), encoding="utf-8")
    print(name, "rms", {s: round(v["rms_db"], 1) for s, v in out["sources"].items()}, flush=True)


if __name__ == "__main__":
    sel = sys.argv[1:]
    for name in SC.SCENARIOS:
        if not sel or any(name.startswith(x) for x in sel):
            run(name)
