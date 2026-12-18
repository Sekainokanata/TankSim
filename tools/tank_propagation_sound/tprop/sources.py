"""Adapters: run the existing dry source models (their own code, unchanged)
and return Source objects (Pa*m at 1 m, vehicle-frame positions).

  track      tank_track_sound/track_sound/tsound  (render_side, _emit captured)
  engine     tank_track_sound/engine_start/estart (STAND-IN for engine v1)
  aux        tank_aux_sound/auxsound              (fan, turret, generator)
  drivetrain tank_drivetrain_sound/dtsound        (gearbox, steering, brakes, final drives; 2026-12-17)
  engine_from_outlets()                           (entry point for engine v1: outlet pressures in, Sources out)
Interior sources leak out through params `leaks` (the gains/low-passes the
source folders use for their own exterior listening mixes).

Positions are in the common vehicle frame (tank_common/vehicle_frame.yaml,
2026-12-17): X forward from the first road-wheel axle, Y left from the hull
centreline, Z up from the ground.  Folders still on the old frame (Y = 0 at
the left track centre) are converted with common.from_sound_legacy (Y + 1.411).
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
from scipy.signal import butter, sosfilt

from .render import Source, PAR, FS
from . import common as CF

PF = Path(__file__).resolve().parents[2]          # the shared folder (/mnt/project-files in the cloud)
for p in (PF / "tank_track_sound" / "track_sound", PF / "tank_track_sound" / "engine_start", PF / "tank_aux_sound",
          PF / "tank_drivetrain_sound"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

TRACK_Y = float(CF.common("track.center_y"))      # 1.411: left track +, right track -
GAP = 2 * TRACK_Y
YC = float(CF.common("frame.origin.y"))      # hull centreline = 0 in the common frame


def _lp(x, fc, order=2):
    return sosfilt(butter(order, fc, "lowpass", fs=FS, output="sos"), x)


def _leak(name, sig, which):
    lk = PAR["leaks"][which]
    return Source(f"{name}@{which}", _lp(sig, lk["lowpass_hz"]) * 10 ** (lk["gain_db"] / 20),
                  np.array(lk["position"], float), "grille" if which != "cabin" else "omni")


# ------------------------------------------------------------------ track
TRACK_GROUP = {"sprocket": "sprocket", "idler": "idler", "touchdown": "touchdown", "hull": "hull_panels",
               "wheel1": "wheels_front", "wheel2": "wheels_front", "wheel3": "wheels_front",
               "wheel4": "wheels_mid", "wheel5": "wheels_mid",
               "wheel6": "wheels_rear", "wheel7": "wheels_rear", "wheel8": "wheels_rear",
               "slap": "top_run", "rub": "top_run", "top": "top_run",
               "scrape": "ground_noise", "grains": "ground_noise", "suction": "ground_noise",
               "bump_stop": "suspension", "ht90": "suspension"}
TRACK_GROUND = {"concrete": "concrete", "gravel": "gravel", "soil": "soil", "mud": "mud",
                "grass": "soil", "snow": "soil"}   # the track model has no grass/snow: nearest kind


def track(speed_ms, ground="concrete", seed=1):
    from tprop import _stub_cad
    _stub_cad.install()
    from tsound import render as TR
    tg = TRACK_GROUND[ground]
    scene = TR.Scene(len(speed_ms) / FS, np.asarray(speed_ms, float), tg, seed=seed)
    got = []

    trim = float(getattr(TR, "TRIM", 1.0))     # track folder's provisional level trim, applied in its _emit (2026-12-17)

    def cap(scene_, out, name, sig, pos_xz, side):
        y = TRACK_Y if side == "L" else -TRACK_Y          # the track folder gives X, Z only
        got.append((name, side, trim * np.asarray(sig, float), np.array([pos_xz[0], y, pos_xz[1]], float)))
    orig = TR._emit
    TR._emit = cap
    try:
        dummy = np.zeros((len(speed_ms), 2))
        for side in ("L", "R"):
            TR.render_side(scene, side, dummy)
    finally:
        TR._emit = orig
    groups = {}
    for name, side, sig, pos in got:
        base = name.rstrip("0123456789") if name not in TRACK_GROUP else name
        g = TRACK_GROUP.get(name, TRACK_GROUP.get(base, "misc"))
        key = f"track_{side}_{g}"
        e = float(np.mean(sig ** 2)) + 1e-30
        if key not in groups:
            groups[key] = [np.zeros(len(speed_ms)), np.zeros(3), 0.0]
        groups[key][0] += sig[:len(speed_ms)]
        groups[key][1] += e * pos
        groups[key][2] += e
    return [Source(k, v[0], v[1] / v[2]) for k, v in groups.items()]


# ------------------------------------------------------------------ engine stand-in
def engine(n, throttle=0.029, omega0_rpm=2000.0, seed=1):
    """Stand-in engine at a fixed throttle (0.029 holds ~2,000-2,070 rpm,
    no load).  Returns (sources, rpm array)."""
    from estart import model as M, acoustics as A
    res = M.run(np.full(n, throttle), np.full(n, M.OFF), np.ones(n, int), warm=1.0, seed=seed,
                omega0=omega0_rpm * np.pi / 30)
    ep = PAR["engine_positions"]
    out = []
    mex = res["mdot_exhaust_bank"]
    u = A.hp(mex / 0.45, 15.0)
    for k, nm in enumerate(("exhaust_L", "exhaust_R")):      # bank 0 assumed left (ESTIMATE)
        a = A._tube(np.ascontiguousarray(u[:, k]), int(1.6 / 520 * FS), 0.7, 0.5, 0.99)
        p = A.RHO / (4 * np.pi) * np.gradient(A.lp(a, 1200, 2)) * FS * 0.6
        out.append(Source(nm, p, np.array(ep[nm]["pos"], float), "exhaust"))
    it, _ = A.intake_sound(res, 1.0)
    out.append(Source("intake", it, np.array(ep["intake"]["pos"], float), "grille"))
    vt = A.valvetrain_ticks(res, 1.0)
    out.append(_leak("valvetrain", vt, "engine_bay"))
    return out, res["rpm"]


# ------------------------------------------------------------------ aux
def aux(w_engine, seed=11):
    from auxsound import fan, turret, generator, render as AR
    n = len(w_engine)
    src = {}
    s, _ = fan.render(w_engine, stage=1, seed=seed)
    src.update(s)
    s, _ = turret.render(w_engine, np.zeros(n), np.zeros(n), np.zeros(n))
    src.update(s)
    s, _ = generator.render(w_engine)
    src.update(s)
    out = []
    for k, sig in src.items():
        g_db, fc = AR.ROUTE["exterior"][AR._route_key(k)]
        sig = np.asarray(sig, float)[:n]
        if g_db == 0.0:
            kind = "grille" if ("outlet" in k or "inlet" in k) else "omni"
            out.append(Source(k, sig, np.array(AR.POS[k], float), kind))
        elif g_db <= -30:
            out.append(_leak(k, sig, "cabin"))
        else:
            out.append(_leak(k, sig, "engine_bay"))
    return out


# ------------------------------------------------------------------ engine v1 (tank_engine_v1, 2026-12-17)
def engine_v1(n, rpm=2000.0, load=0.0, seed=1):
    """Engine v1 (HL 230 exhaust + intake models, tank_engine_v1/v1entry) for
    both muffler outlets and the deck intake grille (res.intake, since
    2026-12-18, 本拠レビュー v3; before that the intake was the stand-in's at
    a fixed throttle, about 58.7 dB at 1 m in every scene).  v1 has no
    valvetrain model, so that stays the stand-in's (engine() run at the same
    speed).  Returns (sources, rpm array, info).  Positions: v1's own outlet
    and intake positions (common frame), checked against params engine_positions."""
    p = PF / "tank_engine_v1"
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))
    from v1entry import engine as V1
    rpm_a = np.full(n, float(rpm)) if np.isscalar(rpm) else np.asarray(rpm, float)
    res = V1.render(rpm_a, load)
    ep = PAR["engine_positions"]
    for k in ("exhaust_L", "exhaust_R", "intake"):
        if np.max(np.abs(np.asarray(res.positions[k], float) - np.asarray(ep[k]["pos"], float))) > 1e-3:
            raise ValueError(f"v1 outlet {k} {res.positions[k]} != params {ep[k]['pos']}")
    if res.intake is None:
        raise ValueError("v1 render returned no intake (tank_engine_v1 older than 2026-12-18?)")
    standin, _ = engine(n + int(1.5 * FS), omega0_rpm=float(np.mean(rpm_a)), seed=seed)
    keep = [s for s in standin if not s.name.startswith("exhaust")]
    for s in keep:
        s.sig = s.sig[int(1.5 * FS):][:n]
    src = engine_from_outlets(res.exhaust_L[:n], res.exhaust_R[:n], res.intake[:n])
    src += [s for s in keep if s.name != "intake"]
    info = {"engine": "v1 (tank_engine_v1/v1entry, HL230 exhaust + intake)", "rpm": float(np.mean(rpm_a)),
            "load": float(np.mean(load)), "fires": int(len(res.fire_time)),
            "intake": "v1 (res.intake, engine_deck.intake_grille)",
            "valvetrain": "stand-in (tank_track_sound/engine_start)"}
    return src, rpm_a, info


# ------------------------------------------------------------------ engine v1 entry point
def engine_from_outlets(exhaust_L, exhaust_R, intake, valvetrain=None):
    """Entry point for engine v1 (D:\\TankSim\\sound, not in the cloud yet).
    Give the outlet sound pressures as Pa*m at 1 m, mono, 48 kHz, all the same
    length: left and right muffler outlets, the deck intake grille, and
    optionally the valvetrain ticks heard inside the engine bay (they leak out
    through the deck like engine_bay).  Positions come from the common vehicle
    frame (params engine_positions -> tank_common engine_deck).  Returns the
    same Source list as engine() so the rest of the chain is unchanged."""
    ep = PAR["engine_positions"]
    out = [Source("exhaust_L", np.asarray(exhaust_L, float), np.array(ep["exhaust_L"]["pos"], float), "exhaust"),
           Source("exhaust_R", np.asarray(exhaust_R, float), np.array(ep["exhaust_R"]["pos"], float), "exhaust"),
           Source("intake", np.asarray(intake, float), np.array(ep["intake"]["pos"], float), "grille")]
    if valvetrain is not None:
        out.append(_leak("valvetrain", np.asarray(valvetrain, float), "engine_bay"))
    return out


def engine_npz(path, n=None):
    """Load an engine v1 export (.npz with exhaust_L, exhaust_R, intake [, valvetrain]
    [, rpm], fs = 48000) and return (sources, rpm or None)."""
    d = np.load(path)
    if "fs" in d and int(d["fs"]) != FS:
        raise ValueError(f"engine npz fs {int(d['fs'])} != {FS}")
    cut = (lambda x: x[:n]) if n else (lambda x: x)
    src = engine_from_outlets(cut(d["exhaust_L"]), cut(d["exhaust_R"]), cut(d["intake"]),
                              cut(d["valvetrain"]) if "valvetrain" in d else None)
    return src, (cut(d["rpm"]) if "rpm" in d else None)


# ------------------------------------------------------------------ drivetrain
def _dt_pos(RD, k):
    """dtsound positions: old frame (Y = 0 at the left track) until that folder
    moves to the common frame; detect by the hull-front point, which sits on
    the centreline (old Y -1.411, common Y 0)."""
    p = RD.POS[k]
    legacy = RD.POS["hull_front"][1] < -0.5
    return np.array(CF.from_sound_legacy(p) if legacy else p, float)


def drivetrain(scenario="05_idle_neutral", seed=7):
    """Run one tank_drivetrain_sound scenario with that folder's own code and
    return (sources, trajectory_inputs).  Exterior sources (final drives, hull
    front plate) are emitted directly; the interior ones leak out through the
    cabin (-35 dB, 700 Hz), the same split as dtsound.render.mix.  A main
    clutch behind the firewall (first version) leaks through the deck grille
    (params leaks.main_clutch) instead.
    trajectory_inputs = dict(vx, wpsi, rpm) per sample, for drivetrain_path()."""
    from dtsound import render as RD, scenarios as DS
    from dtsound.sequence import simulate
    sc = dict(DS.SCENARIOS[scenario])
    pre = sc.pop("pre")
    sc.pop("note", None)
    tr, ev = simulate(DS.shifted(pre, **sc))
    tr, ev = DS.cut(tr, ev, pre - DS.LEAD)
    p, _ = RD.sources(tr, ev, seed=seed)
    k = int(DS.LEAD * FS)
    p = {s: np.asarray(x[k:], float) for s, x in p.items()}
    out = [Source(f"dt_{s}", p[s], _dt_pos(RD, s)) for s in RD.EXTERIOR]
    # main clutch: in the engine bay in the first version (leaks through the deck grille),
    # at the OLVAR input in front of the firewall since 2026-12-17 (then it is an interior
    # source like the others and leaks through the hull, as dtsound.render.mix does)
    in_bay = "main_clutch" in p and _dt_pos(RD, "main_clutch")[0] < float(CF.common("hull.firewall_x"))
    cab = sum(p[s] for s in RD.INTERIOR if not (in_bay and s == "main_clutch"))
    out.append(_leak("dt_interior", cab, "cabin"))
    if in_bay:
        out.append(_leak("dt_main_clutch", p["main_clutch"], "main_clutch"))
    inputs = {"vx": np.asarray(tr["vx"][k:], float), "wpsi": np.asarray(tr["wpsi"][k:], float),
              "rpm": np.asarray(tr["w0"][k:], float) * 30 / np.pi,
              "T_eng": np.asarray(tr["T_eng"][k:], float)}     # engine torque (N m), for v1's load
    return out, inputs


def drivetrain_path(inputs, x0=0.0, y0=0.0, yaw0=0.0):
    """Trajectory from the drivetrain run's forward speed vx (m/s) and yaw rate
    wpsi (rad/s), integrated at 48 kHz and read back by interpolation."""
    from .render import Trajectory
    dt = 1.0 / FS
    yaw = yaw0 + np.concatenate([[0.0], np.cumsum(inputs["wpsi"][:-1]) * dt])
    x = x0 + np.concatenate([[0.0], np.cumsum(inputs["vx"][:-1] * np.cos(yaw[:-1])) * dt])
    y = y0 + np.concatenate([[0.0], np.cumsum(inputs["vx"][:-1] * np.sin(yaw[:-1])) * dt])
    tt = np.arange(len(x)) * dt

    def origin(t):
        t = np.asarray(t, float)
        return np.stack([np.interp(t, tt, x), np.interp(t, tt, y)], axis=-1)
    return Trajectory(origin, lambda t: np.interp(np.asarray(t, float), tt, yaw))
