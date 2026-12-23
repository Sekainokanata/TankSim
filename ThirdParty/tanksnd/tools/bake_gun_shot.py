"""Bake the parts of a main gun shot that are not computed while running.

    python3 tools/bake_gun_shot.py      -> data/gun_shot.json, data/gun_shot.i16

Reads (never writes) tank_weapon_sound. One shot of Pzgr. 39 on the shot clock (0 = the primer fires; the
projectile leaves barrel_time = 9 ms later):

  interior   the gun's mechanism, the empty case, loading and closing (wsound.gunmech), the turret's plates
             (wsound.armor) and the blast outside the loader's hatch: the signals of
             tank_weapon_sound/scripts/make_interior_sources.py, by the source names of data/interior/
  jet        the gas flowing out of the muzzle after the projectile (wsound.muzzle_jet), Pa*m at 1 m,
             mean over all directions

The blast itself and the shock wave of the projectile depend on the listener: weapons.cpp.

Two clocks of the Python scenes are put right here: blast, plates and hatch start when the projectile
leaves (there: when the primer fires), and the jet starts together with the blast (there: 9 ms after it).

Signals: 16 bit, each with its own scale, cut where nothing louder than CUT Pa*m follows.
"""
import json
import sys
from pathlib import Path

import numpy as np

from pyroot import PY_ROOT  # noqa: E402

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PY_ROOT / "tank_weapon_sound"))
sys.dont_write_bytecode = True
from wsound import armor, blast, gunmech, layout, muzzle_jet  # noqa: E402
from wsound.dsp import bl_event  # noqa: E402
from wsound.params import FS, P  # noqa: E402

AMMO, SECONDS, CUT = "Pzgr39", 6.0, 1e-3


def main():
    n = int(SECONDS * FS)
    leaves = float(P("gun", "barrel_time"))
    muzzle, bore = np.array(P("positions", "muzzle"), float), [1, 0, 0]
    mechanism, _, events, _, trunnion = gunmech.sequence(AMMO, SECONDS)
    energy = blast.energy_budget(AMMO)["E_blast"]
    plates, _, _ = armor.interior(energy, muzzle, bore, n, trunnion, leaves)
    c, s, r = blast.direction_terms(muzzle, bore, np.array(layout.point("loader_hatch"), float))
    wave, info = blast.muzzle_event(energy, r, c, s)
    signals = {f"gun_{k}": x for k, x in mechanism.items()} | plates
    signals["loader_hatch_aperture"] = bl_event(wave, leaves + blast.arrival_time(r, info["E_dir"]), 0.05, n)
    signals["jet"], _ = muzzle_jet.source_signal(AMMO, int(0.3 * FS), leaves)

    table, parts, at = [], [], 0
    for name, x in signals.items():
        x = np.asarray(x, float)
        on = np.flatnonzero(np.abs(x) > CUT)
        x = x[on[0]:on[-1] + 1].copy()
        k = min(480, len(x) // 4)                       # no step at the cut
        x[-k:] *= np.linspace(1, 0, k)
        scale = float(np.abs(x).max()) / 32767
        table.append({"name": name, "start": int(on[0]), "at": at, "count": len(x), "scale": scale})
        parts.append(np.round(x / scale).astype("<i2"))
        at += len(x)
    out = {"about": "tank_weapon_sound, one shot, baked by tools/bake_gun_shot.py; signals in gun_shot.i16 (int16 little endian x scale)",
           "ammo": AMMO, "fs": FS, "leaves_s": leaves, "samples": at,
           "turret_axis": [float(layout._v("turret", "axis_x")), float(layout._v("turret", "axis_y"))],
           "trunnion": [float(v) for v in layout._v("gun", "trunnion")], "muzzle": [float(v) for v in muzzle],
           "events_s": {k: round(float(v), 4) for k, v in events.items() if k != "_caps"}, "signals": table}
    (HERE / "data" / "gun_shot.json").write_text(json.dumps(out, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
    (HERE / "data" / "gun_shot.i16").write_bytes(np.concatenate(parts).tobytes())
    print(f"data/gun_shot.i16: {len(table)} signals, {2 * at / 1e6:.1f} MB")


if __name__ == "__main__":
    main()
