"""Bake what the coaxial MG 34 sounds like inside the turret, one round at a time.

    python3 tools/bake_coax.py      -> data/coax.json, data/coax.i16

Reads (never writes) tank_weapon_sound (wsound.mg34). The gun fires from the open bolt, so a round has two
parts, both on the clock of the cycle (0 = the shot, the next one a period later), and the belt has an end:

  fire   recoil, ejection, case into the chute, feeding the belt, bolt against the rear buffer, the blast that
         comes in around the barrel
  lock   the bolt runs home and locks: only if the trigger is still pressed; the first thing heard of a burst
  change a new belt: the clock starts with the last round of the old one; cut where it is silent

VARIANTS of the first two and CHANGES of the last, because no two are alike. Blast and shock wave outside depend
on the listener: weapons.cpp. The signals have the source names of data/interior/. 16 bit, each with its own scale.
"""
import json
import sys
from pathlib import Path

import numpy as np

from pyroot import PY_ROOT  # noqa: E402

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PY_ROOT / "tank_weapon_sound"))
sys.dont_write_bytecode = True
from wsound import blast, mg34  # noqa: E402
from wsound.dsp import bl_event  # noqa: E402
from wsound.params import FS, P  # noqa: E402

VARIANTS, CHANGES, SECONDS, CUT = 6, 2, 0.8, 2e-3


def pieces(x, gap=2400):
    """(first, last + 1) of the parts of x above CUT; less than gap of silence does not divide."""
    on = np.flatnonzero(np.abs(x) > CUT)
    ends = np.flatnonzero(np.diff(on) > gap)
    return zip(on[np.r_[0, ends + 1]], on[np.r_[ends, len(on) - 1]] + 1)


def main():
    period = 60 / P("mg34", "rate")
    n = int(SECONDS * FS)
    wave, _ = blast.muzzle_event(P("mg34", "blast_energy"), 1.0, -1.0, 0.0, "mg34")
    port = bl_event(wave, 0.0, 0.02, n) * 10 ** (P("mg34", "interior_port_db") / 20)
    fade = np.interp(np.arange(n) / FS / period, [0, 1, 2], [0, 1, 0]) ** 0.5         # adds up to a steady rattle
    table, parts, at = [], [], 0

    def keep(name, part, variant, first, x):
        nonlocal at
        k = min(480, len(x) // 4)                               # no step at the cut
        x[len(x) - k:] *= np.linspace(1, 0, k)
        scale = float(np.abs(x).max()) / 32767
        table.append({"name": name.replace("mg_", "mg_coax_"), "part": part, "variant": variant,
                      "start": int(first), "at": at, "count": len(x), "scale": scale})
        parts.append(np.round(x / scale).astype("<i2"))
        at += len(x)

    for lock in (False, True):
        for v in range(VARIANTS):
            sounds = mg34.mechanics("coax", np.array([0.0]), SECONDS, seed=100 + v, lock=lock)
            if not lock:
                sounds["mg_port_blast"] = port
                rattle = mg34.belt_rattle(np.ones(n), 200 + v)
                sounds["mg_link"] = sounds["mg_link"] + fade * mg34.banks("coax")["link"].respond({"rattle": rattle}, n)
            for name, x in sounds.items():
                on = np.flatnonzero(np.abs(x) > CUT)
                keep(name, "lock" if lock else "fire", v, on[0], x[on[0]:on[-1] + 1].copy())
    for v in range(CHANGES):
        for name, x in mg34.change(300 + v).items():
            for i, j in pieces(x):
                keep(name, "change", v, i, x[i:j].copy())
    out = {"about": "tank_weapon_sound mg34, one round, baked by tools/bake_coax.py; signals in coax.i16 (int16 little endian x scale)",
           "fs": FS, "samples": at, "variants": VARIANTS, "changes": CHANGES, "change_s": P("mg34", "change_time"), "period_s": period, "period_jitter": P("mg34", "rate_jitter"),
           "sear": P("mg34", "phase_buffer"), "muzzle": [float(x) for x in P("positions", "coax_muzzle")], "signals": table}
    (HERE / "data" / "coax.json").write_text(json.dumps(out, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
    (HERE / "data" / "coax.i16").write_bytes(np.concatenate(parts).tobytes())
    print(f"data/coax.i16: {len(table)} signals, {2 * at / 1e6:.1f} MB")


if __name__ == "__main__":
    main()
