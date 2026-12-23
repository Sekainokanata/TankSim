"""Dry sources for the interior model, taken from the sibling packages.

Nothing in the sibling folders is changed: their render functions are called
and their listening mixes are bypassed (their `_emit` is wrapped to record
each source signal and position instead of mixing it).

Kinds of source (Src.kind):
  int_ac   acoustic source inside the crew compartment, mono pressure at 1 m (Pa*m)
  force    point force on an interior panel (N), along the panel normal
  bay_ac   acoustic source in the engine bay (Pa*m), heard through the firewall
  ext_ac   acoustic source outside (Pa*m), heard through the openings / head out

All run from one engine speed trace (the drivetrain chain's w0), so the parts
stay in step. The engine itself is a STAND-IN until the PC engine v1 is wired in:
  * mount forces from the chain's engine torque T_eng (its 6th/12th order and
    cylinder-to-cylinder pulsation), through a roll mount (params paths.engine_mount_*)
  * exhaust from engine sound v1 (../tank_engine_v1/v1entry, since 2026-12-17) at the
    chain's rpm, load from the chain's net crank torque (v1.load_from_torque); the left and
    right muffler outlets as two sources at v1's positions. ISOUND_ENGINE=standin gives the
    old estart exhaust
  * intake from engine sound v1's intake model (res.intake, since 2026-12-18); the
    ../tank_track_sound/engine_start intake (filling-and-emptying cylinders at the chain's
    rpm with a load torque added) only with ISOUND_ENGINE=standin or without v1
  * block radiation into the engine bay: dp/dt of the cylinder pressures,
    scaled to the empirical level in params engine_bay.engine_radiation_db_at_1m
"""
from __future__ import annotations

import contextlib
import math
import sys
from dataclasses import dataclass, field

import numpy as np
from scipy.signal import butter, sosfilt

from .params import FS, P, PROJ

sys.dont_write_bytecode = True
# ISOUND_TRACK_ROOT: another copy of tank_track_sound to use (for example a finished earlier
# version while the track folder is being edited). Default: the sibling folder.
import os
TRACK_ROOT = os.environ.get("ISOUND_TRACK_ROOT") or str(PROJ / "tank_track_sound")
for p in (str(PROJ / "tank_drivetrain_sound"), str(PROJ / "tank_aux_sound"),
          os.path.join(TRACK_ROOT, "track_sound"), os.path.join(TRACK_ROOT, "engine_start")):
    if p not in sys.path:
        sys.path.insert(0, p)

GAP = 2.822                  # m, track centre spacing (D 656/21 p.37)
YC = 0.0                     # vehicle frame (tank_common/vehicle_frame.yaml): hull centreline; was -1.411 in the old sound frame
TRACK_Y = GAP / 2            # left track centre +1.411, right -1.411
KMH = 1 / 3.6
SPROCKET_R = 0.4138          # m, drivetrain INTERFACE.md (track speed = w5 * 0.4138)


@dataclass
class Src:
    name: str
    kind: str                       # int_ac | force | bay_ac | ext_ac | aperture
    sig: np.ndarray
    pos: tuple
    panel: str | None = None        # for kind == force
    group: str = ""                 # for the report: engine / track / drivetrain / aux / weapon
    meta: dict = field(default_factory=dict)


def _hp(x, fc, order=2):
    sos = butter(order, fc / (FS / 2), "high", output="sos")
    return sosfilt(sos, x)


def _lp(x, fc, order=2):
    sos = butter(order, fc / (FS / 2), output="sos")
    return sosfilt(sos, x)


def _fit(x, n):
    x = np.asarray(x, float)
    if len(x) >= n:
        return x[:n]
    return np.r_[x, np.zeros(n - len(x))]


# ------------------------------------------------------------------ drivetrain
def drivetrain(script, pre, lead=1.0):
    """Run the chain + drivetrain sources. -> (trace for the clip, list[Src], events)."""
    from dtsound import render as DR
    from dtsound import scenarios as DS
    from dtsound.sequence import simulate
    tr, ev = simulate(script)
    tr, ev = DS.cut(tr, ev, pre - lead)
    # record the hull-front mount force the drivetrain feeds its front-plate bank
    rec = {}
    hull = DR.banks()["hull"]
    orig = hull.respond

    def spy(inputs, n):
        rec["mount"] = np.asarray(inputs["mount"], float).copy()
        return orig(inputs, n)
    hull.respond = spy
    try:
        p, stems = DR.sources(tr, ev)
    finally:
        hull.respond = orig
    k = int(lead * FS)
    p = {s: x[k:] for s, x in p.items()}
    tr = {s: x[k:] for s, x in tr.items()}
    ev = [(t - lead, nm, v) for t, nm, v in ev if t >= lead]
    # 2026-12-17: no level trim here any more (the old -18 dB on the gearbox and steering
    # cases is gone; the drivetrain now gives 96-106 dB at 1 m itself, its 作業メモ 2026-12-17).
    # The main clutch sits at the gearbox input in the crew compartment (D 656/21), so it is an
    # interior source now (it was an engine-bay source). The barrel couplings are new sources.
    out = []
    for name in ("gearbox_case", "steering_case", "brake_L", "brake_R", "linkage", "hydraulics",
                 "main_clutch", "coupling_L", "coupling_R"):
        solid = {"gearbox_case": "gearbox", "steering_case": "steering_gear"}.get(name)
        meta = {"solid": solid} if solid else {}
        out.append(Src(name, "int_ac", p[name], tuple(DR.POS[name]), group="drivetrain", meta=meta))
    for name in ("final_drive_L", "final_drive_R", "hull_front"):
        out.append(Src(name, "ext_ac", p[name], tuple(DR.POS[name]), group="drivetrain"))
    # structure-borne: the same mount force (already through the drivetrain's
    # mount_transfer) into the front plate and the floor at 4 points.
    # 2026-12-23 (本拠: the shift sound was the floor's 25 / 40 Hz): the force is the sum of the
    # forces inside the cases (meshes, dogs, clutch), so it is not passed on below the cases' first
    # wall mode, where the case moves as one rigid body and those forces cancel inside it
    # (paths.gearbox_mount_hp_hz); above it the 4 mounts get unrelated phases (each its own
    # all-pass chain, mount_decorrelators) with the power of the total shared out (gain 0.5 each)
    mf = mount_force_paths(rec["mount"][k:])
    for i, pt in enumerate(P("paths", "gearbox_mount_points")):
        panel = "front" if pt[0] > 0.6 else "floor"
        out.append(Src(f"gearbox_mount{i}", "force", mf[i], tuple(pt), panel, group="drivetrain"))
    return tr, out, ev


def allpass_chain(seed, n_sec, f_lo, f_hi):
    """Second-order all-pass sections (sos rows) at log-random centre frequencies f_lo..f_hi,
    1/3-octave wide: H = (r^2 - 2 r cos(t) z^-1 + z^-2) / (1 - 2 r cos(t) z^-1 + r^2 z^-2).
    Gain 1 at every frequency; two chains with other seeds have unrelated phase above f_lo."""
    rng = np.random.default_rng(seed)
    f0 = np.exp(rng.uniform(math.log(f_lo), math.log(f_hi), n_sec))
    rows = []
    for f in np.sort(f0):
        r = math.exp(-math.pi * 0.23 * f / FS)
        a1, a2 = -2 * r * math.cos(2 * math.pi * f / FS), r * r
        rows.append([a2, a1, 1.0, 1.0, a1, a2])
    return np.array(rows)


def mount_filters():
    """-> (high-pass sos, [all-pass sos per mount], gain per mount) of the gearbox mounts
    (sources.drivetrain and the C++ vehicle mix, tools/bake_vehicle_mix.py)."""
    hp = butter(2, P("paths", "gearbox_mount_hp_hz") / (FS / 2), "high", output="sos")
    npts = len(P("paths", "gearbox_mount_points"))
    dec = P("paths", "gearbox_mount_decorrelation")
    if dec:
        aps = [allpass_chain(int(dec["seed"]) + i, int(dec["sections"]), *dec["band_hz"]) for i in range(npts)]
        g = 1.0 / math.sqrt(npts)
    else:
        aps = [None] * npts
        g = 1.0 / npts
    return hp, aps, g


def mount_force_paths(mf):
    hp, aps, g = mount_filters()
    x = sosfilt(hp, np.asarray(mf, float))
    return [g * (sosfilt(a, x) if a is not None else x) for a in aps]


# ------------------------------------------------------------------ engine
_VF = None


def _vframe():
    """The common vehicle frame (../tank_common/vframe.py), loaded once (2026-12-18, 本拠
    review v3: no hard-coded positions for the intake and the stand-in exhaust)."""
    global _VF
    if _VF is None:
        import importlib.util
        spec = importlib.util.spec_from_file_location("vframe", PROJ / "tank_common" / "vframe.py")
        vf = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(vf)
        _VF = vf.load()
    return _VF


def _engine_v1():
    """Engine sound v1 entry (../tank_engine_v1/v1entry), or None if it is not there.
    ISOUND_ENGINE=standin forces the old stand-in exhaust."""
    if os.environ.get("ISOUND_ENGINE", "v1") == "standin":
        return None
    root = PROJ / "tank_engine_v1"
    if not (root / "v1entry").exists():
        return None
    if str(root) not in sys.path:
        sys.path.insert(0, str(root))
    from v1entry import engine as V1
    return V1


# ------------------------------------------------------------------ engine stand-in
def engine(tr, seed=3):
    """Mount forces from T_eng, plus exhaust / intake / block radiation from estart."""
    n = len(tr["w0"])
    out = []
    # 1. mount forces (roll reaction of the gas-torque pulsation)
    T = _hp(tr["T_eng"], 8.0)
    fn = P("paths", "engine_mount_fn")
    z = P("paths", "engine_mount_zeta")
    # base-transmissibility of a 1-DOF mount, as a bilinear 2nd-order filter
    from scipy.signal import bilinear, lfilter
    wn = 2 * math.pi * fn
    b, a = bilinear([2 * z * wn, wn ** 2], [1, 2 * z * wn, wn ** 2], FS)
    F = lfilter(b, a, T / P("paths", "engine_mount_spacing")) * P("paths", "engine_junction")
    for i, pt in enumerate(P("paths", "mount_points_firewall")):
        out.append(Src(f"engine_mount_fw{i}", "force", (1 if i == 0 else -1) * 0.5 * F, tuple(pt),
                       "firewall", group="engine"))
    for i, pt in enumerate(P("paths", "mount_points_floor")):
        out.append(Src(f"engine_mount_floor{i}", "force", (1 if i == 0 else -1) * 0.5 * F, tuple(pt),
                       "floor", group="engine"))
    # 2. estart cylinders at the chain's rpm (PI on the target, load torque added as friction)
    from estart import acoustics as EA
    from estart import model as EM
    rpm = tr["w0"] * 60 / (2 * math.pi)
    load = float(np.clip(np.mean(tr["T_mc"]), 0, None))
    save = EM.EN["friction_torque_warm"], EM.IN["idle_gov_p"], EM.IN["idle_gov_i"]
    EM.EN["friction_torque_warm"] = save[0] + load
    # estart's governor is an idle governor (small gains). Under load (driving) raise them so it
    # follows the chain's rpm (about +-4 % hunting remains: stand-in only). With no load (idle,
    # traverse in neutral) the raised gains hunt 700-1500 rpm at an 800 rpm target, so keep
    # estart's own gains there (800 rpm: 797-850; 2000 rpm: median 1899)
    # 2026-12-17 本拠の回答 T2: the engine speed comes from the chain (gear ratio x vehicle speed
    # with the clutch in, about 2,670 rpm in 8th at 40 km/h) and the exhaust and block level from
    # v1. The stand-in only supplies the intake waveform at that speed. Its own torque is smaller
    # than v1's, so in 8th (1,313 N m) the added load stalled it at 1,076 rpm. Reduce the added
    # load until the stand-in follows the chain (mean within 3 %). In 8th that leaves 643 N m
    # and a stand-in throttle of 0.18, so the intake waveform is a part-load one there; it only
    # reaches the closed compartment through the ring gap and slits (engine group 69 dB(A) at
    # the driver against the drivetrain's 115), so this was left until the intake moves to v1.
    rpm_chain = float(np.mean(rpm))
    load_used = load
    try:
        for _ in range(6):
            EM.EN["friction_torque_warm"] = save[0] + load_used
            if load_used > 150.0:
                EM.IN["idle_gov_p"], EM.IN["idle_gov_i"] = 1.0, 1.5
            else:
                EM.IN["idle_gov_p"], EM.IN["idle_gov_i"] = save[1], save[2]
            res = EM.run(np.full(n, -1.0), np.zeros(n, np.int64), np.ones(n, np.int64), warm=1.0, seed=seed,
                         omega0=float(tr["w0"][0]), rpm_target=rpm)
            if float(np.mean(res["rpm"])) >= 0.97 * rpm_chain or load_used <= 150.0:
                break
            load_used *= 0.7
    finally:
        EM.EN["friction_torque_warm"], EM.IN["idle_gov_p"], EM.IN["idle_gov_i"] = save
    # 1 m pressure (the estart functions take a distance)
    inn, _ = EA.intake_sound(res, dist=1.0)
    ex_info = {}
    v1 = _engine_v1()
    if v1 is not None:
        # exhaust from engine sound v1 (../tank_engine_v1, 2026-12-17): chain rpm and the chain's
        # net crank torque (6th/12th-order pulsation smoothed off) -> v1 load
        rpm_s = np.maximum(tr["w0"] * 60 / (2 * math.pi), 0.0)
        # 2026-12-18: v1.load_from_torque smooths the torque itself (10 Hz, zero phase, 4 poles),
        # so the raw T_eng goes in (was a 10 Hz 2-pole low pass here first)
        T_net = np.asarray(tr["T_eng"], float)
        v1_load, rep = v1.load_from_torque(rpm_s, T_net, report=True)
        r = v1.render(rpm_s, v1_load)
        for side, sig in (("L", r.exhaust_L), ("R", r.exhaust_R)):
            pos = tuple(float(v) for v in r.positions[f"exhaust_{side}"])
            out.append(Src(f"exhaust_{side}", "ext_ac", _fit(sig, n), pos, group="engine"))
            ex_info[f"exhaust_{side}_db_1m"] = round(20 * math.log10(np.sqrt(np.mean(_fit(sig, n)[FS // 2:] ** 2)) / 2e-5 + 1e-12), 1)
        ex_info.update({"exhaust_model": "v1 (tank_engine_v1/v1entry)", "v1_load_mean": round(float(np.mean(v1_load)), 3),
                        "v1_load_report": {k: (round(float(v), 3) if np.isscalar(v) else None) for k, v in dict(rep).items()}
                        if isinstance(rep, dict) else str(rep)})
    else:
        ex = EA.exhaust_standin(res, dist=1.0)
        # 2026-12-18: positions from vehicle_frame engine_deck.exhaust_outlets (was (-5.05, +-0.55, 1.85))
        for i, pos in enumerate(_vframe().value("engine_deck", "exhaust_outlets")):
            out.append(Src(f"exhaust_{'LR'[i]}", "ext_ac", 0.5 * ex, tuple(float(v) for v in pos), group="engine"))
            ex_info[f"exhaust_{'LR'[i]}_db_1m"] = round(20 * math.log10(np.sqrt(np.mean((0.5 * ex)[FS // 2:] ** 2)) / 2e-5 + 1e-12), 1)
        ex_info["exhaust_model"] = "stand-in (estart exhaust_standin)"
    # intake: 2026-12-18 (review v3) engine sound v1's own intake model (res.intake, Pa*m at 1 m
    # from engine_deck.intake_grille, position res.positions["intake"]); the estart intake only
    # when v1 is not there or has no intake (ISOUND_ENGINE=standin). Was the estart intake at
    # (-3.40, 0, 1.95), then the stand-in at vehicle_frame intake_grille (about 58.7 dB at 1 m
    # in every scene).
    if v1 is not None and getattr(r, "intake", None) is not None:
        inn_sig = _fit(r.intake, n)
        inn_pos = tuple(float(v) for v in r.positions["intake"])
        ex_info["intake_model"] = "v1 (tank_engine_v1/v1entry intake)"
    else:
        inn_sig = inn
        inn_pos = tuple(float(v) for v in _vframe().value("engine_deck", "intake_grille"))
        ex_info["intake_model"] = "stand-in (estart intake_sound)"
    ex_info["intake_db_1m"] = round(20 * math.log10(np.sqrt(np.mean(inn_sig[FS // 2:] ** 2)) / 2e-5 + 1e-12), 1)
    ex_info["intake_standin_db_1m"] = round(20 * math.log10(np.sqrt(np.mean(np.asarray(inn)[FS // 2:] ** 2)) / 2e-5 + 1e-12), 1)
    out.append(Src("intake", "ext_ac", inn_sig, inn_pos, group="engine"))
    # 3. block radiation into the engine bay (combustion noise stand-in)
    pc = res["p_cyl"]                                   # (n, 12) Pa
    d = np.gradient(pc.sum(axis=1)) * FS
    d = _lp(_hp(d, 150.0, 2), 5000.0, 2)
    Lref = P("engine_bay", "engine_radiation_db_at_1m")
    # level law 30 log N (Anderton): scale the reference (2500 rpm full load) by rpm; no load
    # costs 3 dB (combustion part only; mechanical noise stays), estimated
    thr = float(np.clip(np.mean(res["throttle"]), 0.05, 1))
    rpm_m = rpm_chain            # 2026-12-17: the chain's (= v1's) speed, not the stand-in's
    load_v1 = ex_info.get("v1_load_mean")
    lev = thr if load_v1 is None else float(np.clip(load_v1, 0.05, 1))   # v1 load when v1 is there
    L = Lref + 30 * math.log10(max(rpm_m, 300) / 2500) + 10 * math.log10(0.5 + 0.5 * lev)
    target = 2e-5 * 10 ** (L / 20)
    rms = float(np.sqrt(np.mean(d[FS // 2:] ** 2)) + 1e-12)
    eb = _vframe().value("interior", "engine_block")       # 2026-12-18 v4: was (-3.70, YC, 1.0), same value
    blk = d * target / rms
    out.append(Src("engine_block", "bay_ac", blk, (float(eb[0]), YC + float(eb[1]), float(eb[2])), group="engine",
                   meta={"level_db_1m": round(L, 1), "rpm_mean": round(rpm_m), "throttle_mean": round(thr, 2),
                         "level_from": "v1 load" if load_v1 is not None else "stand-in throttle"}))
    # 4. 2026-12-23 (本拠: the engine at the driver about 75 dB, too quiet): the vibration of the
    # engine body through its supports. The front support is a ring on the firewall's recess plate
    # (cad/params/hull.yaml firewall: the plate's hole r 215 mm with 12 bolts carries the flywheel
    # end; docs/engine_aux_cad_2026-12-22.md), so it pushes on a wall of the crew compartment
    # directly. The rear end sits on two posts in the engine bay; their forces reach the crew
    # compartment's floor over the belly plate (engine_junction, like the roll forces above).
    out += engine_support_forces(blk, n)
    info = {**ex_info, "engine_rpm_mean": round(rpm_m), "engine_rpm_chain_mean": round(float(rpm.mean())),
            "standin_rpm_mean": round(float(np.mean(res["rpm"]))), "standin_added_load_Nm": round(load_used),
            "engine_load_Nm": round(load), "engine_throttle_mean": round(thr, 3), "block_level_db_1m": round(L, 1)}
    return out, info


def support_filters():
    """-> (gain of the front ring, one-pole low-pass coefficient a, [all-pass sos of the rear posts],
    gain of a rear post) for engine_support_forces and the C++ vehicle mix."""
    es = P("paths", "engine_support")
    kv = math.sqrt(4 * math.pi / ((RHOC_SRC) ** 2 * float(es["block_surface_m2"]) * float(es["radiation_efficiency"])))
    wc = 2 * math.pi * float(es["displacement_lp_hz"])
    a = math.exp(-wc / FS)
    g_front = float(es["front_stiffness_n_per_m"]) * kv / wc
    dec = es["rear_decorrelation"]
    aps = [allpass_chain(int(dec["seed"]) + i, int(dec["sections"]), *dec["band_hz"]) for i in range(2)]
    g_rear = float(es["rear_stiffness_n_per_m"]) * kv / wc * P("paths", "engine_junction")
    return g_front, a, aps, g_rear


RHOC_SRC = 1.204 * 343.0


def body_highpass():
    """Below the engine body's first own vibration it moves as one piece on its supports (that motion is
    the roll path, engine() 1.): 2nd-order high-pass at engine_support.body_hp_hz."""
    return butter(2, float(P("paths", "engine_support")["body_hp_hz"]) / (FS / 2), "high", output="sos")


def engine_support_forces(block, n):
    """Forces of the engine body's vibration through its supports (2026-12-23).

    The block's surface velocity comes from its radiated sound (the bay source, Pa*m at 1 m in free
    field): W = 4 pi p^2 / (rho c) = rho c S sigma <v^2>, so v = p sqrt(4 pi / ((rho c)^2 S sigma)).
    A rubber support passes F = K x = K v / (j omega) (above its own resonance, where the engine
    hangs nearly still and the support is a spring): the integral, as a one-pole low-pass at
    displacement_lp_hz times K / omega_c (1 / (j omega) above it; the block source is high-passed at
    150 Hz). Front ring: normal to the recess plate. Rear posts: each its own phase (all-pass chain),
    times engine_junction on the way from the engine bay's floor to the crew compartment's floor."""
    from scipy.signal import lfilter
    g_f, a, aps, g_r = support_filters()
    x = lfilter([1 - a], [1, -a], sosfilt(body_highpass(), np.asarray(block, float)))
    es = P("paths", "engine_support")
    out = [Src("engine_support_ring", "force", g_f * x, tuple(float(v) for v in es["ring_point"]), "firewall_recess",
               group="engine")]
    for i, pt in enumerate(P("paths", "mount_points_floor")):
        out.append(Src(f"engine_support_post{i}", "force", g_r * sosfilt(aps[i], x), tuple(pt), "floor", group="engine"))
    return out


# ------------------------------------------------------------------ track
def _track_forces(TR, TC, scene, side, n):
    """Link-to-wheel contact forces per station (same pulses as tsound.render_side)."""
    rng = np.random.default_rng(scene.seed * 31 + (0 if side == "L" else 7))
    v = scene.speed
    s = TC.track_position(v)
    B = TR.banks()
    pitch = TR.PITCH

    def stream(offset, bank, amp, jt=0.4e-3):
        f = np.zeros(n)
        t, ks = TC.event_times(s, pitch, offset)
        for ti in t:
            vi = v[min(int(ti), n - 1)]
            if vi < 0.05:
                continue
            TC.place(f, bank.pick(vi), ti + jt * FS * rng.standard_normal(), amp * (1 + 0.12 * rng.standard_normal()))
        return f
    out = []
    for i, (x, _) in enumerate(TR.G.stations):
        off = (-x) % pitch
        f = stream(off, B["wheel_joint"], 3.0, jt=0.2e-3)      # timing jitter as tsound.render_side
        if 1 <= i <= 6:
            f = f + stream((off + 0.5 * pitch) % pitch, B["top_joint"], 1.0)
        out.append((x, f))
    cush = TR.P("grounds", scene.ground, "drive_cushion")
    spr = stream(0.0, B["sprocket"], cush)
    return out, spr


def _stub_build123d():
    """tsound imports tiger_cad, which imports build123d for its CAD shapes. Only the
    layout numbers are used here, so a stand-in module is enough when build123d is
    not installed (the real one is not needed and is not installed by this package)."""
    try:
        import build123d  # noqa: F401
    except ImportError:
        import types
        m = types.ModuleType("build123d")

        class _Dummy:
            def __init__(self, *a, **k):
                pass
        m.__getattr__ = lambda name: _Dummy
        sys.modules["build123d"] = m


def track(speed, ground="soil", seed=1):
    """speed (m/s per sample, both sides). -> list[Src]"""
    _stub_build123d()
    from tsound import core as TC
    from tsound import render as TR
    n = len(speed)
    scene = TR.Scene(n / FS, np.asarray(speed, float), ground, seed=seed)
    rec = []
    orig = TR._emit

    def spy(sc, out, name, sig, pos_xz, side):
        ty = float(getattr(TR.G, "track_y_left", TRACK_Y))    # tsound in the vehicle frame since 2026-12-17
        y = ty if side == "L" else -ty
        # tsound applies its level trim (level.provisional_trim_db, 2026-12-17) inside _emit,
        # after this point, so apply it here too (1.0 on the 12-16 version, which has no TRIM)
        trim = float(getattr(TR, "TRIM", 1.0))
        rec.append((f"track_{name}_{side}", trim * np.asarray(sig, float), (pos_xz[0], y, pos_xz[1])))
    TR._emit = spy
    try:
        dummy = np.zeros((n, 2))
        for side in ("L", "R"):
            TR.render_side(scene, side, dummy)
    finally:
        TR._emit = orig
    out = []
    # exterior: merge the many per-station sources per side into front / middle / rear groups
    groups = {}
    for name, sig, pos in rec:
        if "_hull_" in name:
            continue                                  # replaced by our own structure path
        side = name[-1]
        if "wheel" in name or "top" in name or "slap" in name or "rub" in name:
            key = f"track_wheels_{['front', 'mid', 'rear'][min(int(-pos[0] / 1.4), 2)]}_{side}"
        else:
            key = name
        g = groups.setdefault(key, [np.zeros(n), [], 0.0])
        g[0] += _fit(sig, n)
        w = float(np.mean(sig ** 2)) + 1e-30
        g[1].append((np.array(pos), w))
        g[2] += w
    for key, (sig, pw, wt) in groups.items():
        pos = sum(p * w for p, w in pw) / wt
        out.append(Src(key, "ext_ac", sig, tuple(pos), group="track"))
    # structure-borne: station forces into the lower side plates (arm bearing) and the
    # opposite plate (torsion bar anchor); sprocket into the front plate
    tr_side = TR.P("hull_side_plate", "transmissibility")
    zb = P("paths", "arm_bearing_z")
    a_sh, t_sh = P("paths", "arm_normal_share"), P("paths", "torsion_bar_share")
    tr_side = tr_side * 10 ** (P("paths", "hull_path_trim_db") / 20)   # 本拠 追補 3-4 (not the exterior TRIM)
    # 2026-12-18 本拠レビュー v4: positions from the common frame (interior.arm_bearing,
    # torsion_bar_anchor, sprocket_mount; the inner wall hull_inner.lower_half_width 0.900).
    # The stations taken into the crew compartment: from the firewall's front face
    # (hull_inner.firewall_front_x -2.555, was -2.35 = the turret ring's rear end) to the front
    # end of interior.track_force_x_range (0.90). See 作業メモ_2026-12-17_修正.md §12.
    F = _vframe()
    ya = float(F.value("interior", "arm_bearing")["y"])
    tb = F.value("interior", "torsion_bar_anchor")
    x_lo = float(F.value("hull_inner", "firewall_front_x"))
    x_hi = float(F.value("interior", "track_force_x_range")[1])
    y_spr = float(F.value("interior", "sprocket_mount")[1])
    for side in ("L", "R"):
        st, spr = _track_forces(TR, TC, scene, side, n)
        sgn = 1.0 if side == "L" else -1.0
        y_near = YC + sgn * ya
        y_far = YC - sgn * float(tb["y"])
        pn, pf = ("side_low_L", "side_low_R") if side == "L" else ("side_low_R", "side_low_L")
        for i, (x, f) in enumerate(st):
            if not (x_lo < x < x_hi):
                continue                               # stations behind the firewall: engine-bay hull, skipped
            fh = TC.lowpass1(f, 2000.0) * tr_side
            out.append(Src(f"arm{i + 1}_{side}", "force", a_sh * fh, (x, y_near, zb), pn, group="track"))
            out.append(Src(f"tbar{i + 1}_{side}", "force", t_sh * fh, (x + float(tb["dx"]), y_far, float(tb["z"])),
                           pf, group="track"))
        sp = P("paths", "sprocket_point")
        out.append(Src(f"sprocket_mount_{side}", "force",
                       P("paths", "sprocket_share") * TC.lowpass1(spr, 3000.0) * tr_side,
                       (sp[0], YC + sgn * y_spr, sp[2]), "front", group="track"))
    return out


# ------------------------------------------------------------------ aux
def aux(w_engine, pedal=None, stage=1, smoke=None, turret_az=0.0):
    """Fans, generator, traverse (pump runs whenever the engine runs).
    smoke: the switch (0/1 per sample) of the turret smoke extractor (2026-12-18, 本拠レビュー v3;
    tank_aux_sound/auxsound/smoke_fan.py): inlet and motor inside the turret (int_ac), the
    discharge above the roof under the cover (ext_ac, into the compartment through the roof).
    None = off (no sources). turret_az: rad, for the fan position."""
    from auxsound import fan, generator, render as AR, turret
    n = len(w_engine)
    out = []
    src, _ = fan.render(w_engine, stage)
    g, _ = generator.render(w_engine)
    ped = np.zeros(n) if pedal is None else _fit(pedal, n)
    ts, _ = turret.render(w_engine, ped, np.zeros(n), np.zeros(n))
    allsrc = {**src, **g, **ts}
    pos = AR.POS if hasattr(AR, "POS") else {}
    for name, sig in allsrc.items():
        if not isinstance(sig, np.ndarray) or sig.ndim != 1:
            continue
        p = pos.get(name)
        if p is None:
            continue
        if name.startswith("fan_gearbox") or name == "generator":
            kind = "bay_ac"
        elif name.startswith("fan"):
            kind = "ext_ac"
        else:
            kind = "int_ac"
        out.append(Src(name, kind, _fit(sig, n), tuple(p), group="aux"))
        if name == "turret_shell":
            out.append(Src("turret_shell_ext", "ext_ac", _fit(sig, n), tuple(p), group="aux"))
    if smoke is not None and np.any(np.asarray(smoke) > 0.5):
        from auxsound import smoke_fan as SF
        ssrc, _ = SF.render(_fit(np.asarray(smoke, float), n), turret_az)
        spos = SF.positions(turret_az)
        for name, kind in (("smoke_fan_inlet", "int_ac"), ("smoke_fan_outlet", "ext_ac")):
            out.append(Src(name, kind, _fit(ssrc[name], n), tuple(spos[name]), group="aux"))
    return out


# ------------------------------------------------------------------ weapons (slot)
def weapons(n=None, groups=None, hatch="closed"):
    """Interior weapon sources from the weapon thread (2026-12-17, 本拠 review v2 T2):
    ../tank_weapon_sound/out/interior_sources/interior_sources.json (turret 0 deg, el 0 deg).
    Pa*m signals are free-field point sources inside the compartment (int_ac). The loader's
    hatch aperture carries the free-field pressure outside the hatch (Pa) and goes through
    the finite-aperture model (paths.Interior.H_aperture): hatch "closed" uses the leak
    radius of the json, "open" the full area of params openings.loader_hatch.
    groups: the json groups to keep (None = all). n: length (None = longest signal).
    Returns [] if the json is not there."""
    import json
    from scipy.io import wavfile
    f = PROJ / "tank_weapon_sound" / "out" / "interior_sources" / "interior_sources.json"
    if not f.exists():
        return []
    d = json.loads(f.read_text(encoding="utf-8"))
    assert int(d["fs"]) == FS
    sel = [e for e in d["sources"] if e.get("signal") and (groups is None or e["group"] in groups)]
    sigs = {}
    for e in sel:
        fs, x = wavfile.read(f.parent / e["signal"])
        assert fs == FS
        x = x.astype(float)
        sigs[e["id"]] = x[:, 0] if x.ndim > 1 else x
    if n is None:
        n = max((len(x) for x in sigs.values()), default=0)
    muzzle = None
    try:
        import importlib.util
        spec = importlib.util.spec_from_file_location("vframe", PROJ / "tank_common" / "vframe.py")
        vf = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(vf)
        muzzle = tuple(vf.load().muzzle_position(0.0, 0.0))
    except Exception:                            # noqa: BLE001
        pass
    out = []
    for e in sel:
        pos = tuple(float(v) for v in e["pos_vehicle_by_az"]["0"])
        x = _fit(sigs[e["id"]], n)
        if e["group"] == "aperture":
            rad = None if hatch == "open" else float(e["radius_m"]["closed_leak"])
            out.append(Src(e["id"], "aperture", x, pos, group="weapon",
                           meta={"opening": "loader_hatch", "radius": rad, "toward": muzzle}))
        else:
            out.append(Src(e["id"], "int_ac", x, pos, group="weapon_" + e["group"]))
    return out


@contextlib.contextmanager
def quiet():
    yield
