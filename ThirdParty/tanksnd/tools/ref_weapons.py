"""Reference values and waveforms for tests/test_weapons.cpp, from tank_weapon_sound (read only).

    python3 tools/ref_weapons.py        -> tests/ref/weapons/{scenes.json, y_<scene>.f32}

Each scene is one main-gun shot heard at one point: the muzzle blast, the precursor and the
projectile shock, direct path only, dry (no absorption, ground, head), placed as render._path
places them (pre 4 ms) and drawn with dsp.bl_event. That is what tanksnd::weap renders.
"""
import os
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parents[1]
WS = Path(os.environ.get("TANKSND_PY_ROOT", "/mnt/project-files")) / "tank_weapon_sound"
OUT = HERE / "tests" / "ref" / "weapons"


def main():
    sys.path.insert(0, str(WS))
    sys.dont_write_bytecode = True
    from wsound import blast, gunmech, shock
    from wsound.dsp import bl_event
    from wsound.params import FS, P

    MZ = np.array(P("positions", "muzzle"), float)

    def dry(out, func, t, seg_dur, pre=0.004):
        i0 = int(math.floor(t * FS - pre * FS))
        frac0 = t - i0 / FS
        n = int((seg_dur + pre) * FS) + 512
        seg = bl_event(func, frac0, seg_dur, n)
        a, b = max(i0, 0), min(i0 + len(seg), len(out))
        if b > a:
            out[a:b] += seg[a - i0:b - i0]

    def ext(r, ang, z=1.6):
        a = math.radians(ang)
        return [MZ[0] + r * math.cos(a), MZ[1] + r * math.sin(a), z]

    scenes = [("near_25m_90", "Pzgr39", ext(25, 90), None), ("near_25m_150", "Pzgr39", ext(25, 150), None),
              ("close_5m_10", "Pzgr39", ext(5, 10), None), ("above_6m_120", "Pzgr39", ext(6, 120, 6.0), None)]
    scenes += [(f"ammo_{a}_100m_20", a, ext(100, 20), None) for a in ["Pzgr39", "Pzgr40", "Sprgr", "Gr39HL"]]
    scenes += [("far_300m_90", "Pzgr39", ext(300, 90), None), ("far_1000m_45", "Pzgr39", ext(1000, 45), None),
               ("target_Pzgr39_800m", "Pzgr39", [MZ[0] + 800, MZ[1] + 10, 1.6], 800),
               ("target_Pzgr40_1500m", "Pzgr40", [MZ[0] + 1500, MZ[1] + 20, 1.6], 1500)]
    OUT.mkdir(parents=True, exist_ok=True)
    rec = []
    t_shot = 0.02
    for name, ammo, L, aim in scenes:
        L = np.asarray(L, float)
        bore = np.array([1.0, 0.0, 0.0])
        if aim is not None:
            el = shock.aim_elevation(MZ, bore, aim, ammo)
            bore = np.array([math.cos(el), 0, math.sin(el)])
        eb = blast.energy_budget(ammo)
        c, s_el, r = blast.direction_terms(MZ, bore, L)
        f, ib = blast.muzzle_event(eb["E_blast"], r, c, s_el, "blast")
        ta = blast.arrival_time(r, ib["E_dir"])
        fp, ip = blast.muzzle_event(eb["E_precursor"], r, c, s_el, "mg34")
        tp = t_shot + ta - P("blast", "precursor_lead") * min(1.0, 10.0 / r)
        tr = shock.trajectory_for(ammo, MZ, bore)
        a = shock.arrival(tr, L)
        ev = [("blast", t_shot + ta, 8 * ib["T_s"] + 0.04, f), ("precursor", tp, 8 * ip["T_s"] + 0.02, fp)]
        sh = None
        if a is not None:
            dp, T = shock.whitham(a["M"], a["b"], P("gun", "calibre"), P("ammo", ammo)["length"]["value"])
            tau = blast.rise_time(dp)
            fs_, t0 = shock.n_wave(dp, T, tau)
            ev.append(("shock", t_shot + a["t_arr"] - t0, T + 6 * tau + 0.02, fs_))
            sh = {"t_emit": a["t_emit"], "t_arr": a["t_arr"], "M": a["M"], "r_ray": a["r_ray"], "b": a["b"],
                  "dp": dp, "T": T, "tau": tau}
        t_end = max(e[1] + e[2] for e in ev) + 0.05
        n = int(t_end * FS)
        y = np.zeros(n)
        for e in ev:
            dry(y, e[3], e[1], e[2])
        y.astype("<f4").tofile(OUT / f"y_{name}.f32")
        rec.append({"name": name, "ammo": ammo, "listener": L.tolist(), "bore": bore.tolist(), "t_shot": t_shot,
                    "n": n, "cos": c, "sin_el": s_el, "r": r, "arrival": ta,
                    "blast": {k: ib[k] for k in ("peak_pa", "T_s", "dir_db", "r_handoff", "rise_s", "E_dir")},
                    "precursor": {k: ip[k] for k in ("peak_pa", "T_s", "dir_db", "r_handoff", "rise_s", "E_dir")},
                    "shock": sh, "events": [[e[0], e[1], e[2]] for e in ev]})
        print(name, n, [round(e[1], 4) for e in ev])
    # directivity on a grid, both tables
    grid = []
    for cth in np.linspace(-1, 1, 21):
        for se in (0.0, 0.3, 0.7, 1.0):
            grid.append([float(cth), se, blast.directivity_db(cth, se, "blast"), blast.directivity_db(cth, se, "mg34")])
    recoil = {}
    for am in P.raw["ammo"]:
        rs = gunmech.recoil_sim(am)
        recoil[am] = {k: rs[k] for k in ("v_recoil", "E_free", "E_recoil", "F_buffer_const", "F_rec0", "t_recoil_end",
                                          "t_battery", "v_battery", "I_free", "max_x")}
    budget = {am: blast.energy_budget(am) for am in P.raw["ammo"]}
    hand = [[E, blast.handoff_radius(E)] for E in (1e3, 1e4, 1e5, 1e6, 3.466e6, 1e7)]
    json.dump({"fs": FS, "muzzle": MZ.tolist(), "scenes": rec, "directivity": grid, "recoil": recoil,
               "budget": budget, "handoff": hand}, open(OUT / "scenes.json", "w", encoding="utf-8"), indent=1, default=float)


if __name__ == "__main__":
    main()
