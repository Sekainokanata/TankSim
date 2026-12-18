"""Render all listening WAVs into out/ and write out/render_report.json.
Run from tank_weapon_sound/:  python3 scripts/render_all.py"""
import math
import sys
import time
import zlib
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from wsound import armor, blast, gunmech, mg34, muzzle_jet, render, shock   # noqa: E402
from wsound.params import FS, P, YC                              # noqa: E402

MZ = np.array(P("positions", "muzzle"), float)
EAR_Z = 1.6
t0 = time.time()
mixes, groups, info = {}, {}, {}


def ext_listener(r, ang_deg, base=MZ):
    a = math.radians(ang_deg)
    return np.array([base[0] + r * math.cos(a), base[1] + r * math.sin(a), EAR_Z])


def add_env(name, dry, r):
    """name -> with the listening-only surroundings, name_dry -> free field over flat ground."""
    mixes[name + "_dry"] = render.fade(dry.copy())
    mixes[name] = render.fade(render.outdoor_env(dry, r))
    pending.extend([name, name + "_dry"])


pending = []


def take(group):
    groups.setdefault(group, []).extend(pending)
    pending.clear()


def jet_seed(name):
    """砲口ジェットの乱数の種。WAV の名前の CRC-32 の下 3 桁(実行ごとに変わらない)。
    2026-12-17 までは hash(name) % 1000 で、Python の文字列ハッシュが起動ごとに変わるため WAV が毎回少し違っていた。"""
    seed = zlib.crc32(name.encode("utf-8")) % 1000
    info.setdefault("jet_seeds", {})[name] = seed
    return seed


def main_gun_exterior(name, ammo, listener, dur, bore=(1.0, 0.0, 0.0), aim=None):
    n = int(dur * FS)
    out = np.zeros((n, 2))
    eb = blast.energy_budget(ammo)
    bore = np.asarray(bore, float)
    if aim is not None:
        el = shock.aim_elevation(MZ, bore, aim, ammo)
        bore = np.array([math.cos(el), 0, math.sin(el)])
    i_b = render.add_blast(out, eb["E_blast"], MZ, bore, listener, MZ, 0.02, "blast", eb["E_precursor"])
    tr = shock.trajectory_for(ammo, MZ, bore)
    a = P("ammo", ammo)
    i_s = render.add_shock(out, tr, P("gun", "calibre"), a["length"]["value"], listener, MZ, 0.02)
    # gas outflow after the shot (jet noise), weighted with the blast directivity
    jet, bd = muzzle_jet.source_signal(ammo, int(0.2 * FS), 0.0, seed=jet_seed(name))
    gfun = lambda u: 10 ** (blast.directivity_db(float(u @ bore), 0.0) / 20)
    render.add_signal(out, jet, MZ + 0.5 * bore, listener, MZ, 0.02 + P("gun", "barrel_time"), gfun)
    add_env(name, out, float(np.linalg.norm(np.asarray(listener) - MZ)))
    info[name] = {"jet_acoustic_J": round(float(np.trapezoid(bd["Wa"], bd["t"]))), "jet_dur_ms": round(bd["t"][-1] * 1e3, 1),
                  "ammo": ammo, "listener": [round(float(v), 1) for v in listener], "blast": i_b, "shock": i_s,
                  "E_blast_MJ": round(eb["E_blast"] / 1e6, 3)}


# ---- exterior, Pzgr. 39
for r, ang in [(25, 90), (25, 150)]:
    k = f"gun_near_Pzgr39_{r}m_{ang}deg"
    main_gun_exterior(k, "Pzgr39", ext_listener(r, ang), 1.5)
    take("gun_near")
for ammo in ["Pzgr39", "Pzgr40", "Sprgr", "Gr39HL"]:
    k = f"gun_ammo_{ammo}_100m_20deg"
    main_gun_exterior(k, ammo, ext_listener(100, 20), 1.5)
    take("gun_ammo")
for r, ang in [(300, 90), (1000, 45)]:
    k = f"gun_far_Pzgr39_{r}m_{ang}deg"
    main_gun_exterior(k, "Pzgr39", ext_listener(r, ang), r / 340.3 + 1.2)
    take("gun_far")
# ---- target side: shock first, blast later
for ammo, rng_, off in [("Pzgr39", 800, 10), ("Pzgr40", 1500, 20)]:
    k = f"target_{ammo}_{rng_}m_off{off}m"
    L = np.array([MZ[0] + rng_, MZ[1] + off, EAR_Z])
    main_gun_exterior(k, ammo, L, rng_ / 340.3 + 1.3, aim=rng_)
    take("target")
print("exterior done", round(time.time() - t0, 1))

# ---- turret interior, full firing and loading sequence
dur = 6.0
n = int(dur * FS)
src, pos, ev, rc, Ftr = gunmech.sequence("Pzgr39", dur)
eb = blast.energy_budget("Pzgr39")
a_src, a_pos, a_info = armor.interior(eb["E_blast"], MZ, [1, 0, 0], n, Ftr)
src.update(a_src); pos.update(a_pos)
hatch = P("positions", "loader_hatch")
groups["interior"] = []
groups["interior_open"] = []
for ear_name, look in [("loader_ear", P("positions", "breech")), ("gunner_ear", MZ)]:
    ear = P("positions", ear_name)
    for hatch_state, a_ap in [("closed", P("gun", "leak_radius")), ("open", P("gun", "hatch_radius"))]:
        if ear_name == "gunner_ear" and hatch_state == "open":
            continue
        leak, li = render.hatch_leak(eb["E_blast"], MZ, [1, 0, 0], hatch, ear, n, a_ap)
        k = f"interior_Pzgr39_{ear_name.replace('_ear', '')}_hatch_{hatch_state}"
        mixes[k] = render.fade(render.interior_mix(src, pos, ear, look, 0.2, [leak]))
        groups["interior" if hatch_state == "closed" else "interior_open"].append(k)
        info[k] = {"leak": li}
info["interior_events_s"] = {k: v for k, v in ev.items() if k != "_caps"}
info["interior_armor"] = a_info
info["recoil"] = {k: (round(v, 4) if isinstance(v, float) else v) for k, v in rc.items() if not hasattr(v, "shape")}
info["impact_caps_db"] = ev["_caps"][:20]
print("interior done", round(time.time() - t0, 1))

# ---- MG 34
times, T = mg34.shot_times(15, 0.2, seed=2)
dur = 1.8
n = int(dur * FS)
E_mg = P("mg34", "blast_energy")
port = 10 ** (P("mg34", "interior_port_db") / 20)
groups["mg_interior"] = []
for mount, ear_name in [("coax", "gunner_ear"), ("hull", "radio_ear")]:
    msrc = mg34.mechanics(mount, times, dur)
    rpos = P("positions", mg34.MOUNTS[mount]["receiver"])
    mpos = {k: rpos for k in msrc}
    # muzzle blast entering by the port: blast at 1 m from the muzzle, -26 dB, placed at the receiver
    mz = np.array(P("positions", mg34.MOUNTS[mount]["muzzle"]))
    f, inf = blast.muzzle_event(E_mg, 1.0, -1.0, 0.0, "mg34")
    bl = np.zeros(n)
    for t in times:
        bl += render.bl_event(f, t + 1.0 / 340.3, 0.02, n)
    msrc["mg_port_blast"] = bl * port * 1.0
    mpos["mg_port_blast"] = rpos
    ear = P("positions", ear_name)
    k = f"mg_interior_{mount}_{ear_name.replace('_ear', '')}"
    mixes[k] = render.fade(render.interior_mix(msrc, mpos, ear, rpos, 0.2))
    groups["mg_interior"].append(k)
for r, ang in [(50, 90), (100, 20)]:
    mz = np.array(P("positions", "coax_muzzle"))
    L = ext_listener(r, ang, mz)
    out = np.zeros((n + int(r / 340.3 * FS), 2))
    tr = shock.fly(mz, [1, 0, 0], P("mg34", "v0"), P("mg34", "bullet_mass"), P("mg34", "bullet_d"),
                   P("mg34", "bullet_length"), 1.0, t_max=2.0)
    ib = is_ = None
    for t in times:
        ib = render.add_blast(out, E_mg, mz, [1, 0, 0], L, mz, t, "mg34")
        is_ = render.add_shock(out, tr, P("mg34", "bullet_d"), P("mg34", "bullet_length"), L, mz, t)
    k = f"mg_exterior_coax_{r}m_{ang}deg"
    add_env(k, out, r)
    take("mg_exterior")
    info[k] = {"blast_one_round": ib, "shock_one_round": is_}
print("mg done", round(time.time() - t0, 1))

rep = render.write_groups(mixes, groups, {"details": info})
for k, v in rep["files"].items():
    print(k, v)
print("gain", rep["gain_dbfs_per_pa"])
