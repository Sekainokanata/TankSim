"""Drivetrain sound sources (pressure at 1 m, Pa*m) from a simulated run,
and the offline listening mix (exterior and interior).

Sources (2026-12-17: common vehicle frame of tank_common/vehicle_frame.yaml,
m, X forward from road wheel 1, Y left from the hull centreline, Z up from
the ground; positions in params/drivetrain.yaml "positions"):
  interior  gearbox_case   OLVAR case: mesh whine, rattle, churning, dog clunks,
                           ratchet, synchro, valve clicks, and the main
                           clutch plates' friction through the case
            steering_case  L 600 C: bevel + planetary whine, steering clutch
                           friction, pump whine, valve clicks
            brake_L/R      Argus disc ringing and friction noise
            linkage        gear lever and rods
            hydraulics     oil hiss (direct pressure)
            main_clutch    at the OLVAR input (D 656/21 p.45): the plates'
                           own ringing, heard through the closed case (-20 dB)
            coupling_L/R   knocks of the barrel gear couplings of the
                           intermediate shafts (D 656/21 p.112), inner end,
                           through the steering case
  exterior  final_drive_L/R  final drive cases outside the hull (+ the knocks of
                           the outer couplings) + the hull side plate they are
                           bolted to (2026-12-17)
            hull_front     the 100/60 mm front plates, excited through the
                           mounts of gearbox, steering unit and final drives

The listening mix (distance, simple panning, a hull/firewall loss, a
cabin reverb) is a stand-in for UE + Steam Audio and is NOT to be ported.
"""
from __future__ import annotations

import json
import math
from functools import lru_cache

import numpy as np
from scipy.io import wavfile
from scipy.signal import butter, fftconvolve, lfilter

from . import events as EV
from . import friction as FR
from . import gears as GR
from . import gearset as GS
from .modal import Bank, disc_modes, plate_modes, rod_modes
from .params import C_AIR, FS, P, ROOT

OUT = ROOT / "out"
DEBUG = None          # set to {} to keep every force signal


def _vframe():
    """tank_common/vframe.py next to this folder (cloud: /mnt/project-files,
    PC: D:\\TankSim\\tools), or TANK_COMMON."""
    import os
    import sys
    d = os.environ.get("TANK_COMMON", str(ROOT.parent / "tank_common"))
    if d not in sys.path:
        sys.path.insert(0, d)
    import vframe
    return vframe.load()


def _positions():
    F = _vframe()
    pos = {}
    for k in ("gearbox_case", "steering_case", "brake_L", "brake_R", "linkage", "hydraulics",
              "main_clutch", "coupling_L", "coupling_R", "final_drive_L", "final_drive_R"):
        pos[k] = tuple(F.drivetrain(k))      # 2026-12-17: common frame only (tank_common drivetrain section)
    pos["hull_front"] = tuple(F.source("transmission_front"))
    return pos, np.array(F.source("driver")), np.array(P("positions", "ear_exterior"), float)


POS, EAR_INT, EAR_EXT = _positions()
INTERIOR = ["gearbox_case", "steering_case", "brake_L", "brake_R", "linkage", "hydraulics", "main_clutch",
            "coupling_L", "coupling_R"]
EXTERIOR = ["final_drive_L", "final_drive_R", "hull_front"]
BOSS = P("gearbox", "bearing_boss_factor")
FREE_POINTS = ("churn",)      # inputs spread over the walls (not at a bearing boss)


@lru_cache(None)
def banks():
    rib = P("gearbox", "housing_rib")            # ribbed castings (2026-12-17)
    gb = Bank.box("gearbox", P("gearbox", "housing_dims"), P("gearbox", "housing_wall"),
                  P("gearbox", "housing_eta"), seed=11, rib=rib)
    sc = Bank.box("steering", P("steering", "housing_dims"), P("steering", "housing_wall"),
                  P("gearbox", "housing_eta"), seed=12, rib=rib)
    fdL = Bank.box("final_L", P("final_drive", "housing_dims"), P("final_drive", "housing_wall"),
                   P("gearbox", "housing_eta"), seed=13, rib=rib)
    fdR = Bank.box("final_R", P("final_drive", "housing_dims"), P("final_drive", "housing_wall"),
                   P("gearbox", "housing_eta"), seed=14, rib=rib)
    eta_h = P("hull", "hull_eta")
    fp = P("hull", "front_plate")
    gp = P("hull", "glacis_plate")
    f1, M1, r1 = plate_modes(fp[0], fp[1], fp[2], 6000, 80)
    f2, M2, r2 = plate_modes(gp[0], gp[1], gp[2], 6000, 80)
    hull = Bank("hull", np.r_[f1, f2], np.r_[M1, M2], np.r_[r1, r2], eta_h, seed=15)
    fd_, Md, rd = disc_modes(P("brakes", "disc_radius"), P("brakes", "disc_thickness"))
    eta_d = P("friction_noise", "disc_eta")
    brL = Bank("brake_L", fd_ * 1.00, Md, rd, eta_d * 3, seed=16)
    brR = Bank("brake_R", fd_ * 1.02, Md, rd, eta_d * 3, seed=17)
    fc, Mc, rc = disc_modes(P("friction_noise", "clutch_plate_radius"), P("friction_noise", "clutch_plate_thickness"))
    clutch = Bank("main_clutch", fc, Mc * 0.5, rc, eta_d * 2, seed=18)   # 2 steel plates ring together (approx.)
    fr, Mr, rr = rod_modes(0.8, 0.025)
    lever = Bank("linkage", fr, Mr, rr, 0.01, seed=19)
    # hull side plate next to each final drive (2026-12-17, 本拠の判断 5)
    sp = P("final_drive", "side_plate_patch")
    fs_, Ms_, rs_ = plate_modes(sp[0], sp[1], sp[2], 6000, 80)
    sdL = Bank("side_L", fs_, Ms_, rs_, eta_h, seed=21)
    sdR = Bank("side_R", fs_ * 1.01, Ms_, rs_, eta_h, seed=22)
    return dict(gearbox=gb, steering=sc, final_L=fdL, final_R=fdR, hull=hull, side_L=sdL, side_R=sdR,
                brake_L=brL, brake_R=brR, main_clutch=clutch, linkage=lever)


def _lp(x, fc, order=2):
    b, a = butter(order, fc / (FS / 2))
    return lfilter(b, a, x)


def _angle(w):
    return np.cumsum(w) / FS


def sources(tr, events, seed=7):
    """-> dict source name -> pressure at 1 m (Pa*m), plus stems for the report."""
    B = banks()
    n = len(tr["w0"])
    rng = np.random.default_rng(seed)
    gear = tr["gear"].astype(int)
    split = tr["split"]
    # the splitter changes while the clutch is out; the layshaft is then
    # brought to its new speed by the synchro (~0.1 s), not in one sample
    sB = _soft(split, 0.04)
    w_lay = tr["w2"] * ((1 - sB) / GS.SPLIT_RATIO["A"] + sB / GS.SPLIT_RATIO["B"])
    th_lay = _angle(w_lay)
    th_out = tr["th3"]
    ifd = P("ratios", "final_drive")
    ibev = P("ratios", "bevel")
    F = {k: {} for k in B}                         # bank -> point -> force
    stems = {}

    F_raw = {k: 0.0 for k in B}                    # bank -> summed force before the boss factor

    def add(bank, pt, x):
        F_raw[bank] = F_raw[bank] + x
        if bank in ("gearbox", "steering", "final_L", "final_R") and pt not in FREE_POINTS:
            x = x * BOSS            # bearing bosses: stiffer than mid-wall (2026-12-17)
        if DEBUG is not None:
            DEBUG[f"{bank}/{pt}"] = DEBUG.get(f"{bank}/{pt}", 0) + x
        d = F[bank]
        d[pt] = d.get(pt, 0.0) + x

    # ---- gearbox meshes -------------------------------------------------
    meshes = {m.name: m for m in GS.gearbox_meshes()}
    for s_i, s in enumerate("AB"):
        m = meshes[f"split_{s}"]
        loaded = (split == s_i).astype(float)
        u = m.z * th_lay / (2 * np.pi)
        f_l = GR.loaded_mesh_force(m, u, tr["T_mc"] * m.r_ref / m.r1, seed=100 + s_i, mask=loaded)
        # the other splitter gear runs loose on the input shaft
        z_in = GS.SPLIT[s][0]
        r_in = m.r1
        te = GR.MeshTE(z_in, m.z, 200 + s_i, 0.4).te(u)
        f_r = GR.rattle_dof(th_lay, m.r_ref, GS.disc_J(r_in, GS.BS), r_in, tr["w2"], P("gearbox", "loose_gear_drag"),
                            te, loaded, GR.K_RATTLE, GR.BL, 4)
        add("gearbox", f"split_{s}", f_l + f_r)
    for k in range(4):
        m = meshes[f"main_{k + 1}"]
        g_this = {2 * k + 1, 2 * k + 2}
        loaded = np.isin(gear, list(g_this)).astype(float)
        u = m.z * th_lay / (2 * np.pi)
        T_ref = tr["T_dog"] * m.r_ref / m.r2               # torque on the layshaft gear
        f_l = GR.loaded_mesh_force(m, u, T_ref, seed=110 + k, mask=_soft(loaded))
        te = GR.MeshTE(m.z, GR.other_teeth(m), 210 + k, 0.4).te(u)
        f_r = GR.rattle_dof(th_lay, m.r_ref, GS.disc_J(m.r2, GS.BM), m.r2, tr["w3"], P("gearbox", "loose_gear_drag"),
                            te, loaded, GR.K_RATTLE, GR.BL, 4)
        add("gearbox", f"main_{k + 1}", f_l + f_r)
        stems[f"rattle_main_{k + 1}_rms_N"] = float(np.sqrt((f_r ** 2).mean()))
        stems[f"whine_main_{k + 1}_rms_N"] = float(np.sqrt((f_l ** 2).mean()))
    m = meshes["reverse"]
    loaded = (gear == -1).astype(float)
    u = m.z * th_lay / (2 * np.pi)
    f_l = GR.loaded_mesh_force(m, u, tr["T_dog"] * m.r_ref / m.r2, seed=120, mask=_soft(loaded))
    te = GR.MeshTE(m.z, GR.other_teeth(m), 220, 0.4).te(u)
    f_r = GR.rattle_dof(th_lay, m.r_ref, GS.disc_J(m.r2, GS.BM), m.r2, tr["w3"], P("gearbox", "loose_gear_drag"),
                        te, loaded, GR.K_RATTLE, GR.BL, 4)
    add("gearbox", "reverse", f_l + f_r)
    add("gearbox", "churn", GR.churn_force(w_lay, rng, P("gear_noise", "churn_noise")))
    # dog clunk: the dog torque's fast part through the dog radius (0.10 m, est.)
    add("gearbox", "dog", FR.highpass(tr["T_dog"], 60.0) / 0.10 * 0.5)
    # synchro: cone friction while it brakes/accelerates the input group
    v_sync = np.where(np.abs(tr["T_sync"]) > 1.0, 2.0, 0.0)      # cone sliding speed (est.)
    add("gearbox", "synchro", FR.friction_force(tr["T_sync"], v_sync, np.abs(tr["T_sync"]) / (0.1 * 0.08),
                                                0.1, 0.08, rng))

    # ---- steering unit --------------------------------------------------
    for m in GS.steering_meshes():
        if m.name == "bevel":
            u = m.z * th_out / (2 * np.pi)
            f = GR.loaded_mesh_force(m, u, tr["T_dog"], seed=130, prof_scale=0.6, var=0.08)
            add("steering", "bevel", f)
        else:
            side = m.name[-1]
            ths = tr["th5"] if side == "L" else tr["th6"]
            rel = th_out / ibev - ths * ifd
            u = m.z * rel / (2 * np.pi)
            T_h = tr["T_hL"] if side == "L" else tr["T_hR"]
            # 3 planets, ring 108 (in-phase meshes), carrier angle as before
            f = GR.planet_mesh_force(m, u, T_h * 0.25 / 3, rel * (1 - 27 / 108), 3, 108,
                                     seed=131 + (side == "R"))
            add("steering", f"planet_{side}", f)
    mu_st = P("steering", "clutch_mu_kinetic")
    for j in range(4):
        N = tr[f"N_st{j}"] * P("steering", "clutch_capacity") / (P("steering", "clutch_drum_ratio") * mu_st * P("steering", "clutch_radius"))
        v = tr[f"slip_st{j}"] * P("steering", "clutch_drum_ratio") * P("steering", "clutch_radius")
        f = FR.friction_force(tr[f"T_st{j}"] / P("steering", "clutch_drum_ratio"), v, N, mu_st,
                              P("steering", "clutch_radius"), rng, rough=0.03)   # in oil: smoother
        add("steering", f"clutch_{j}", f)
        stems[f"steer_clutch_{j}_rms_N"] = float(np.sqrt((f ** 2).mean()))
    add("steering", "pump", EV.pump_force(tr["th0"], int(P("steering", "pump_teeth")), rng))

    # ---- brakes -----------------------------------------------------------
    for side, ws, Tb, Nb in (("L", tr["w5"], tr["T_bL"], tr["N_bL"]), ("R", tr["w6"], tr["T_bR"], tr["N_bR"])):
        v = ws * ifd * P("brakes", "mean_radius")
        f = FR.friction_force(Tb, v, Nb, P("brakes", "mu_kinetic"), P("brakes", "mean_radius"), rng)
        add(f"brake_{side}", "pad", f)
        add("steering", f"brake_mount_{side}", 0.3 * f)
        stems[f"brake_{side}_rms_N"] = float(np.sqrt((f ** 2).mean()))

    # ---- main clutch (at the OLVAR input, inside the case) --------------------
    v = tr["slip_mc"] * P("main_clutch", "mean_radius")
    f = FR.friction_force(tr["T_mc"], v, tr["N_mc"], P("main_clutch", "mu_kinetic"),
                          P("main_clutch", "mean_radius"), rng)
    add("main_clutch", "face", f)
    # the plate pack sits on the input shaft: its friction force reaches the
    # case through the input bearing (same transfer as a mesh)
    add("gearbox", "main_clutch", GR.BT * f)
    stems["main_clutch_rms_N"] = float(np.sqrt((f ** 2).mean()))

    # ---- barrel gear couplings of the intermediate shafts (D 656/21 p.112) ----
    # the half-shaft torque crosses the coupling gaps (dead zone in chain.py);
    # each take-up of the gap is a knock: fast part of the torque / tooth radius,
    # half into the steering case (inner coupling), half into the final drive
    # case (outer coupling)
    r_c = P("steering", "coupling_radius")
    for side in "LR":
        T_h = tr[f"T_h{side}"]
        knock = FR.highpass(T_h, 60.0) / r_c * 0.5
        add("steering", f"coupling_{side}", knock)
        add(f"final_{side}", "coupling", knock)
        gap = tr[f"hgap{side}"]
        stems[f"coupling_{side}_knock_rms_N"] = float(np.sqrt((knock ** 2).mean()))
        stems[f"coupling_{side}_gap_fraction"] = float(np.mean(gap > 0.5))

    # ---- final drives -------------------------------------------------------
    for side, ths, T_h in (("L", tr["th5"], tr["T_hL"]), ("R", tr["th6"], tr["T_hR"])):
        m1, m2 = GS.final_meshes(side)
        u1 = m1.z * ths * ifd / (2 * np.pi)
        f1 = GR.loaded_mesh_force(m1, u1, T_h, seed=140 + (side == "R"))
        u2 = m2.z * ths / (2 * np.pi)
        zr, zs = 54, 14
        T_ring = T_h * 42 / 19 * zr / zs                    # reaction on the fixed ring
        # 4 planets on the fixed ring (54 teeth: 13.5 per planet, sequential
        # phasing), carrier = sprocket shaft
        f2 = GR.planet_mesh_force(m2, u2, T_ring / 4, ths, 4, zr, seed=142 + (side == "R"))
        add(f"final_{side}", "spur", f1)
        add(f"final_{side}", "planet", f2)
        stems[f"final_{side}_rms_N"] = float(np.sqrt(((f1 + f2) ** 2).mean()))

    # ---- events ---------------------------------------------------------------
    sfr = tr["steer_frac"]
    for (tgt, pt), x in EV.event_forces(events, n, rng).items():
        add(tgt, pt, x)

    # ---- modal responses --------------------------------------------------------
    p = {}
    p["gearbox_case"] = B["gearbox"].respond(F["gearbox"], n)
    st_case = {k: v for k, v in F["steering"].items() if not k.startswith("coupling_")}
    p["steering_case"] = B["steering"].respond(st_case, n)
    for side in "LR":
        p[f"coupling_{side}"] = B["steering"].respond({f"coupling_{side}": F["steering"][f"coupling_{side}"]}, n)
    p["brake_L"] = B["brake_L"].respond(F["brake_L"], n)
    p["brake_R"] = B["brake_R"].respond(F["brake_R"], n)
    p["linkage"] = B["linkage"].respond(F["linkage"], n) + 0.3 * B["gearbox"].respond(
        {"lever_base": sum(F["linkage"].values()) * 0.4}, n)
    # the plates' own ringing, inside the closed case
    p["main_clutch"] = B["main_clutch"].respond(F["main_clutch"], n) * 10 ** (P("main_clutch", "case_transmission") / 20)
    p["final_drive_L"] = B["final_L"].respond(F["final_L"], n)
    p["final_drive_R"] = B["final_R"].respond(F["final_R"], n)
    # + the hull side plate the case is bolted to (2026-12-17, 本拠の判断 5): same
    # mount transfer and corner as hull_front, side_share of the bearing forces
    tr_m, fc = P("hull", "mount_transfer"), P("hull", "mount_corner_hz")
    shs = P("final_drive", "side_share")
    for side in "LR":
        fsd = np.asarray(F_raw[f"final_{side}"], float)
        y = B[f"side_{side}"].respond({"flange": _lp(fsd, fc) * tr_m * shs}, n)
        stems[f"final_drive_{side}_side_plate_rms_Pa_at_1m"] = float(np.sqrt((y ** 2).mean()))
        p[f"final_drive_{side}"] = p[f"final_drive_{side}"] + y
    rate = np.abs(np.gradient(sfr.sum(axis=1))) * FS
    p["hydraulics"] = EV.oil_hiss(tr["hyd"], rate, rng, n)
    # hull front: mount forces of the units (low-passed by the mounts)
    tr_m, fc = P("hull", "mount_transfer"), P("hull", "mount_corner_hz")
    mount = F_raw["gearbox"] + F_raw["steering"] + (1 - shs) * (F_raw["final_L"] + F_raw["final_R"])
    p["hull_front"] = B["hull"].respond({"mount": _lp(np.asarray(mount, float), fc) * tr_m}, n)
    for k, v in p.items():
        stems[f"{k}_rms_Pa_at_1m"] = float(np.sqrt((v ** 2).mean()))
    return p, stems


def _soft(mask, t=0.01):
    """5-10 ms fade of a 0/1 load mask (the dog takes up the load)."""
    a = math.exp(-1 / (t * FS))
    return lfilter([1 - a], [1, -a], mask)


def _emit(out, sig, pos, ear, extra_gain=1.0):
    p = np.asarray(pos, float)
    d = p - ear
    r = max(float(np.linalg.norm(d)), 0.3)
    delay = r / C_AIR
    k = int(round(delay * FS))
    s = np.zeros_like(sig)
    s[k:] = sig[:len(sig) - k] * extra_gain / r
    # ear axis along Y (listener faces the vehicle / faces forward): pan by d_y
    az = math.atan2(d[1], abs(d[0]) + 1e-6)
    pan = 0.5 - 0.5 * math.sin(az)                    # 0 = left, 1 = right
    out[:, 0] += s * math.cos(pan * math.pi / 2)
    out[:, 1] += s * math.sin(pan * math.pi / 2)


@lru_cache(None)
def _cabin_ir():
    """Small steel cabin: exponentially decaying noise, RT60 0.25 s (estimate)."""
    rng = np.random.default_rng(5)
    L = int(0.35 * FS)
    t = np.arange(L) / FS
    ir = rng.standard_normal((L, 2)) * np.exp(-6.9 * t / 0.25)[:, None]
    b, a = butter(1, 4000 / (FS / 2))
    ir = lfilter(b, a, ir, axis=0)
    return ir / np.sqrt((ir ** 2).sum(axis=0)) * 0.5


def mix(p, where):
    n = len(next(iter(p.values())))
    out = np.zeros((n, 2))
    if where == "exterior":
        for k in EXTERIOR:
            _emit(out, p[k], POS[k], EAR_EXT)
        # interior sources leak out through the hull and the open hatches (estimate: -35 dB, dull)
        leak = _lp(sum(p[k] for k in INTERIOR), 700.0)
        _emit(out, leak, (-1.0, 0.0, 1.9), EAR_EXT, 10 ** (-35 / 20))
    else:
        for k in INTERIOR:                    # main clutch now inside the fighting compartment
            _emit(out, p[k], POS[k], EAR_INT)
        for k in EXTERIOR:                                          # heard through the front plates
            _emit(out, _lp(p[k], 800.0), POS[k], EAR_INT, 10 ** (-20 / 20) if k != "hull_front" else 1.0)
        rev = fftconvolve(out.mean(axis=1), _cabin_ir()[:, 0])[:n]
        out[:, 0] += rev
        out[:, 1] += fftconvolve(out.mean(axis=1), _cabin_ir()[:, 1])[:n] * 0.0 + rev * 0.9
    fade = int(0.05 * FS)
    out[:fade] *= np.linspace(0, 1, fade)[:, None]
    out[-fade:] *= np.linspace(1, 0, fade)[:, None]
    return out


def write(name_to_mix, report_extra=None):
    """name -> stereo Pa. One common gain per listening position, so loudness
    compares between files of the same position."""
    OUT.mkdir(parents=True, exist_ok=True)
    report = {"files": {}}
    for where in ("exterior", "interior"):
        items = {k: v for k, v in name_to_mix.items() if k.endswith(where)}
        if not items:
            continue
        peak = max(np.abs(x).max() for x in items.values())
        gain = 10 ** (-1 / 20) / peak
        report[f"gain_dbfs_per_pa_{where}"] = round(20 * np.log10(gain), 2)
        for k, x in items.items():
            wavfile.write(OUT / f"{k}.wav", FS, (x * gain * 32767).astype(np.int16))
            report["files"][k] = {"peak_pa": round(float(np.abs(x).max()), 4),
                                  "leq_db_spl": round(float(10 * np.log10((x ** 2).mean() / 4e-10)), 1)}
    if report_extra:
        report.update(report_extra)
    return report
