"""Offline renderer of the track and running gear sound (design doc ch. 4).

    python -m tsound.render            all listening WAVs into ../out/
    python -m tsound.render --quick    one short file, for testing

Sources per side (positions from the CAD layout, cad/tiger_cad/layout.py):
  sprocket engagement   link window + sprocket teeth, at the sprocket
  ground touchdown      link grousers on the ground, in front of wheel 1
  wheel over joints     8 stations x 3 tyres, bottom run, link + wheels
  top run on wheels     stations 2-7, top run resting on the tyres
  top-run slap          random slaps of the sagging top run (speed^2)
  idler wrap            links onto the idler rim
  guide tooth rub       tyres brushing the guide horns (noise)
  ground noises         scrape, grains (gravel), suction (mud)
  hull side plate       structure-borne share of the wheel forces
  bump run only         bump stop strike, HT90 damper flow and knock
Each source is propagated to the listener with its own delay, 1/r and a
simple pan; the far (right) track is low-passed for hull shadowing.

2026-12-17 (review #19): positions come from the common vehicle frame
(tank_common/vehicle_frame.yaml: X forward, Y left, Z up, origin first
road-wheel axle / hull centre line / ground). Levels are now summed from
the source signals (per source, both sides together) and the overall level
is that of the pressure at the listener point (sum of all sources before
panning), not the mean of the two panned channels (which read 3 dB low).
"""
from __future__ import annotations

import json
import sys
from dataclasses import dataclass, field
from math import asin, atan2, sin, pi
from pathlib import Path

import numpy as np
from scipy.io import wavfile

from . import core as C
from .core import FS, P, STEPS

FRAME_DIR = Path(__import__("os").environ.get("TANK_COMMON_DIR", str(C.ROOT.parent / "tank_common")))
sys.path.insert(0, str(FRAME_DIR))
import vframe  # noqa: E402

FR = vframe.load()

sys.path.insert(0, str(C.ROOT / "cad"))
from tiger_cad import layout as LO      # noqa: E402
from tiger_cad import running_gear as RG  # noqa: E402

PITCH = RG.TR.pitch / 1000
N_LINKS = int(RG.TR.links_per_side)
OUT = C.TS / "out"
KMH = 1 / 3.6


# --------------------------------------------------------------- geometry
@dataclass
class Geometry:
    sprocket: tuple
    idler: tuple
    stations: list
    front_angle: float      # lower run entry angle at the front (rad)
    rear_angle: float
    idler_n_eff: float
    track_y_left: float = 1.411      # vehicle frame: left track centre +1.411, right -1.411


def geometry() -> Geometry:
    ix, pins, gap = LO.solve_track()
    zc = LO.wheel_centre_height()
    t2 = LO.pin_line_offset()
    rw = RG.RW.diameter / 2 + t2
    spr = (np.array([LO.SPL.x, RG.SP.center_height]), RG.sprocket_pitch_radius())
    idl = (np.array([ix, LO.IDL.z]), RG.P["idler"].diameter / 2 + t2)
    first = (np.array([LO.station_x(0), zc]), rw)
    last = (np.array([LO.station_x(int(LO.ST.count) - 1), zc]), rw)
    f_out, s_in = LO._ext_tangent(*first, *spr)
    i_out, l_in = LO._ext_tangent(*idl, *last)
    fa = atan2(s_in[1] - f_out[1], s_in[0] - f_out[0])
    ra = atan2(i_out[1] - l_in[1], l_in[0] - i_out[0])
    n_eff = 2 * pi * idl[1] / RG.TR.pitch
    # positions (m) in the common vehicle frame; the CAD layout above is only
    # used for the track angles and the idler pitch radius
    rgv = lambda k: FR.value("running_gear", k)  # noqa: E731
    st = [(float(x), 0.0) for x in rgv("wheel_axle_x")]
    g = Geometry((rgv("sprocket_x"), rgv("sprocket_z")), (rgv("idler_x"), rgv("idler_z")),
                 st, abs(fa), abs(ra), n_eff, track_y_left=FR.value("track", "center_y"))
    # the CAD layout and the frame must agree (both from tiger131-sim layout)
    assert abs(g.sprocket[0] - LO.SPL.x / 1000) < 2e-3 and abs(g.idler[0] - ix / 1000) < 2e-3
    return g


G = geometry()


# --------------------------------------------------------------- pulses
# mass of one link in the impacts: link + pin (本拠 2026-12-17, 1-3); the CAD value
# RG.TR.link_mass (26.76 kg) is the link without the pin
LINK_MASS = float(P("contact", "impact_link_mass"))


def _banks():
    if "contact" in STEPS:
        m_s = P("contact", "sprocket_eff_mass_factor") * LINK_MASS
        m_i = P("contact", "idler_eff_mass_factor") * LINK_MASS
        lev = P("contact", "idler_contact_lever")
    else:           # first version, for the step table
        m_s, m_i, lev = 14.0, 12.0, 1.0
    e_s = P("contact", "steel_restitution")
    E_star = 210e9 / (2 * (1 - 0.29 ** 2))
    k_spr = 4 / 3 * E_star * np.sqrt(P("contact", "sprocket_radius"))
    k_idl = 4 / 3 * E_star * np.sqrt(P("contact", "idler_contact_radius"))
    fs = P("contact", "sprocket_impact_factor")
    idl_f = lev * sin(2 * pi / G.idler_n_eff)
    grid = C.SPEED_GRID
    b = {
        "sprocket": C.PulseBank(lambda v: C.hc_pulse(m_s, k_spr, 1.5, e_s, v * fs), grid),
        "idler": C.PulseBank(lambda v: C.hc_pulse(m_i, k_idl, 1.5, e_s, v * idl_f), grid),
    }
    k_t = (P("contact", "tyre_youngs_modulus") * RG.RW.tyre_width / 1000
           * P("contact", "tyre_contact_length") / (RG.RW.tyre_thickness / 1000))
    zeta = 0.5 * 0.15
    ks = P("suspension", "torsion_wheel_rate") / 3
    d, L = P("contact", "joint_dip_depth"), P("contact", "joint_dip_length")
    b["wheel_joint"] = C.PulseBank(lambda v: C.dip_pulse(v, P("contact", "wheel_unsprung_mass"),
                                                          ks, k_t, zeta, d, L), grid)
    b["top_joint"] = C.PulseBank(lambda v: C.dip_pulse(v, P("contact", "top_run_mass_per_wheel"),
                                                        0.0, k_t, zeta, d * 0.6, L), grid)
    b["k_tyre"] = k_t
    return b


_BANKS = None


def banks():
    global _BANKS
    if _BANKS is None:
        _BANKS = _banks()
    return _BANKS


_GROUND_BANKS = {}


def ground_bank(ground: str):
    if ground not in _GROUND_BANKS:
        k, n, e = (P("grounds", ground, x) for x in ("stiffness", "exponent", "restitution"))
        m = LINK_MASS
        sa = sin(G.front_angle)
        _GROUND_BANKS[ground] = C.PulseBank(lambda v: C.hc_pulse(m * 0.6, k, n, e, v * sa,
                                                                 t_max=0.15), C.SPEED_GRID)
    return _GROUND_BANKS[ground]


# --------------------------------------------------------------- bodies
_BODIES = None


def bodies():
    global _BODIES
    if _BODIES is None:
        hp = P("hull_side_plate")
        sa = P("swing_arm")
        _BODIES = {
            "link": C.ModalBody.from_fem("link", compact_radius=P("radiation", "compact_radius", "link")),
            "wheel": C.ModalBody.from_fem("wheel", compact_radius=P("radiation", "compact_radius", "wheel")),
            "sprocket": C.ModalBody.from_fem("sprocket", compact_radius=P("radiation", "compact_radius", "sprocket")),
            "idler": C.ModalBody.from_fem("idler", compact_radius=P("radiation", "compact_radius", "idler")),
            "hull": C.plate_body(P("hull_side_plate", "length"), P("hull_side_plate", "height"),
                                 P("hull_side_plate", "thickness"), P("hull_side_plate", "loss_factor")),
            "arm": C.beam_body(P("swing_arm", "length"), P("swing_arm", "section_height"),
                               P("swing_arm", "section_width"), P("swing_arm", "loss_factor")),
        }
    return _BODIES


# --------------------------------------------------------------- scene
@dataclass
class Scene:
    duration: float
    speed: np.ndarray                   # m/s per sample
    ground: str
    seed: int = 1
    bump: dict | None = None            # {"x0": m ahead of wheel 1, "height": m, "length": m}
    stems: dict = field(default_factory=dict)        # numbers (e.g. max_travel_m)
    sig: dict = field(default_factory=dict)          # name -> pressure at the listener (both sides)
    mono: np.ndarray | None = None                   # total pressure at the listener point


def _listener():
    """Vehicle frame: beside the left track, `distance` from its centre."""
    return np.array([P("listener", "x"), G.track_y_left + P("listener", "distance"),
                     P("listener", "height")])


TRIM = 10 ** (P("level", "provisional_trim_db") / 20) if "trim" in STEPS else 1.0
# direct-pressure sources (Pa at 1 m) were calibrated against the body
# output of the first version, so they take the same radiation correction
DIRECT = C.RAD_NORM
# provisional idler level (2026-12-17, see params contact.idler_gain_db)
IDLER_GAIN = 10 ** (P("contact", "idler_gain_db") / 20) if "idler" in STEPS else 1.0


def _emit(scene, out, name, sig, pos_xz, side):
    """Propagate one source signal (pressure at 1 m) to the stereo out."""
    lx = _listener()
    y = G.track_y_left if side == "L" else -G.track_y_left
    p = np.array([pos_xz[0], y, pos_xz[1]])
    r = np.linalg.norm(p - lx)
    s = C.delay_gain(sig, r / C.C_AIR, TRIM / r)
    if side == "R":
        s = C.lowpass1(s, P("listener", "far_side_lowpass")) * P("listener", "far_side_gain")
    az = atan2(p[0] - lx[0], lx[1] - p[1])
    pan = 0.5 + 0.5 * np.sin(az)               # 0 = left ear (rear), 1 = right ear (front)
    out[:, 0] += s * np.cos(pan * pi / 2)
    out[:, 1] += s * np.sin(pan * pi / 2)
    # levels: sum the signals (not their rms values), before panning
    scene.sig[name] = scene.sig.get(name, 0) + s
    scene.mono = s.copy() if scene.mono is None else scene.mono + s


def render_side(scene: Scene, side: str, out: np.ndarray):
    rng = np.random.default_rng(scene.seed * 10 + (0 if side == "L" else 1))
    n = len(scene.speed)
    v = scene.speed
    s = C.track_position(v)
    B, BD = banks(), bodies()
    wear = 1 + 0.15 * rng.standard_normal(N_LINKS)          # per link, fixed: repeats every 96 links
    jitter = lambda: 1 + 0.12 * rng.standard_normal()       # noqa: E731
    gk = P("grounds", scene.ground, "grains")
    hf = C.hf_grains()

    def stream(offset, bank, amp=1.0, wear_on=True, jt=0.4e-3):
        """Force signal of one periodic event stream."""
        f = np.zeros(n)
        peaks = []
        t, ks = C.event_times(s, PITCH, offset)
        for ti, k in zip(t, ks):
            ti += jt * FS * rng.standard_normal()
            vi = v[min(int(ti), n - 1)]
            if vi < 0.05:
                continue
            g = amp * jitter() * (wear[k % N_LINKS] if wear_on else 1)
            pulse = bank.pick(vi)
            C.place(f, pulse, ti, g)
            peaks.append((ti, g * pulse.max()))
        return f, peaks

    def hf_layer(peaks, level):
        x = np.zeros(n)
        for ti, pk in peaks:
            C.place(x, hf[rng.integers(len(hf))], ti, level * pk)
        return x

    # 1. sprocket engagement
    cush = P("grounds", scene.ground, "drive_cushion")
    f, pk = stream(0.0, B["sprocket"], amp=cush)
    sig = BD["link"].respond(f, "sprocket_window") + BD["sprocket"].respond(f, "tooth_tip_tangential")
    sig += hf_layer(pk, 2e-6 * DIRECT)
    _emit(scene, out, "sprocket", sig, G.sprocket, side)

    # 2. idler wrap
    f, pk = stream(0.37 * PITCH, B["idler"], amp=cush * IDLER_GAIN)
    sig = BD["link"].respond(f, "wheel_path_centre") + BD["idler"].respond(f, "rim_radial")
    sig += hf_layer(pk, 1.5e-6 * DIRECT)
    _emit(scene, out, "idler", sig, G.idler, side)

    # 3. ground touchdown at the front of the ground contact
    f, pk = stream(0.61 * PITCH, ground_bank(scene.ground))
    sig = BD["link"].respond(f, "grouser_bottom")
    if scene.ground == "concrete":
        sig += hf_layer(pk, 1e-6 * DIRECT)
    _emit(scene, out, "touchdown", sig, (G.stations[0][0] + P("positions", "touchdown_dx"),
                                        P("positions", "touchdown_z")), side)

    # 4./5. wheels over joints (bottom run) and top run on wheels 2-7
    hull_force = np.zeros(n)
    for i, (x, _) in enumerate(G.stations):
        off = (-x) % PITCH
        f, _ = stream(off, B["wheel_joint"], amp=3.0, jt=0.2e-3)
        hull_force += f
        sig = BD["wheel"].respond(f / 3, "rim_radial") * 3 + BD["link"].respond(
            f, "wheel_path_outer" if i % 2 else "wheel_path_centre")
        _emit(scene, out, f"wheel{i + 1}", sig, (x, P("positions", "bottom_run_z")), side)
        if 1 <= i <= 6:
            f2, _ = stream((off + 0.5 * PITCH) % PITCH, B["top_joint"], amp=1.0)
            sig = BD["wheel"].respond(f2, "rim_radial") + BD["link"].respond(f2, "wheel_path_centre")
            _emit(scene, out, f"top{i + 1}", sig, (x, P("positions", "top_run_z")), side)

    # 6. top-run slaps (random, rate ~ speed^2)
    rate0 = P("contact", "top_slap_rate")
    lam = rate0 * (v / (30 * KMH)) ** 2 / FS
    hits = np.nonzero(rng.random(n) < lam)[0]
    f = np.zeros(n)
    for h in hits:
        vi = 0.1 * v[h] * rng.rayleigh(1.0)
        C.place(f, B["top_joint"].pick(max(vi * 10, 0.3)), h, P("contact", "top_slap_gain") * (1.0 + 0.5 * rng.random()))
    if len(hits):
        st = 1 + rng.integers(6)
        _emit(scene, out, "slap", BD["link"].respond(f, "wheel_path_outer")
              + BD["wheel"].respond(f, "rim_radial"), (G.stations[st][0], P("positions", "top_run_z")), side)

    # 7. guide tooth rub: noise at the joint rate, level ~ speed
    rub = C.bandnoise(n, 300, 6000, rng) * (v / (30 * KMH)) * P("ground_noise", "rub_force_n")
    rub *= 0.6 + 0.4 * np.cos(2 * pi * s / PITCH) ** 2
    _emit(scene, out, "rub", BD["link"].respond(rub, "guide_tooth_tip"),
          (G.stations[3][0], P("positions", "rub_z")), side)

    # 8. ground noises
    vrel = v / (30 * KMH)
    t_td, _ = C.event_times(s, PITCH, 0.61 * PITCH)
    sc = P("grounds", scene.ground, "scrape")
    if sc > 0:
        env = np.zeros(n)
        grain = np.exp(-np.arange(int(0.025 * FS)) / (0.008 * FS))
        for ti in t_td:
            C.place(env, grain, ti, 1.0)
        x = C.bandnoise(n, 600, 5000, rng) * env * sc * vrel * P("ground_noise", "scrape_pa") * DIRECT
        _emit(scene, out, "scrape", x, (G.stations[0][0] + P("positions", "touchdown_dx"), 0.0), side)
    if gk > 0:
        x = np.zeros(n)
        rate = gk * 900 * vrel / FS
        idx = np.nonzero(rng.random(n) < rate)[0]
        for h in idx:
            fc = rng.uniform(1500, 7000)
            L = int(FS * rng.uniform(0.002, 0.008))
            tt = np.arange(L) / FS
            click = np.sin(2 * pi * fc * tt) * np.exp(-tt * fc / 60) * rng.rayleigh(1.0)
            C.place(x, click, h, P("ground_noise", "grain_click_pa") * gk * DIRECT)
        xpos = G.stations[rng.integers(8)][0]
        _emit(scene, out, "grains", x, (xpos, 0.0), side)
    su = P("grounds", scene.ground, "suction")
    if su > 0:
        t_lift, _ = C.event_times(s, PITCH, 0.13 * PITCH)
        x = np.zeros(n)
        L = int(0.06 * FS)
        tt = np.arange(L) / FS
        for ti in t_lift:
            burst = C.bandnoise(L, 70, 450, rng) * (tt / 0.01) * np.exp(-tt / 0.012)
            C.place(x, burst, ti, su * P("ground_noise", "suction_pa") * DIRECT
                    * min(vrel[min(int(ti), n - 1)], 1.5) * jitter())
        _emit(scene, out, "suction", x, (G.stations[-1][0] - 0.3, 0.05), side)

    # 9. hull side plate, structure-borne
    tr = P("hull_side_plate", "transmissibility")
    hf_hull = C.lowpass1(hull_force, 2000.0) * tr
    _emit(scene, out, "hull", BD["hull"].respond(hf_hull, "drive"), tuple(P("positions", "hull_plate")), side)

    # 10. bump: suspension travel, bump stop and HT90 dampers
    if scene.bump:
        _bump(scene, side, s, out, rng)


def _bump(scene, side, s, out, rng):
    """Each station passes a cosine bump on the ground; a 1-DOF station
    (3 tyres on the ground, torsion bar to the (fixed) hull, HT90 on
    stations 1 and 8) gives the travel; past the stop travel a metal
    strike; damper flow noise ~ |velocity|^1.5 and a knock on reversal."""
    BD = bodies()
    n = len(s)
    k_t = 3 * banks()["k_tyre"]
    ks = P("suspension", "torsion_wheel_rate")
    m = 3 * P("contact", "wheel_unsprung_mass")
    stop = P("suspension", "travel_to_bump_stop")
    dampers = [int(x) - 1 for x in str(P("suspension", "damper_stations")).split(",")]
    c_d = 0.6 * np.sqrt(ks * m)
    c_t = 2 * 0.075 * np.sqrt(k_t * m)
    b = scene.bump
    E_star = 210e9 / (2 * (1 - 0.29 ** 2))
    strike_bank = C.PulseBank(lambda vv: C.hc_pulse(P("suspension", "bump_stop_eff_mass"),
                                                    P("suspension", "bump_stop_stiffness"), 1.5,
                                                    0.4, vv), C.SPEED_GRID)
    for i, (x, _) in enumerate(G.stations):
        u = (s - (b["x0"] - x)) / b["length"]     # position of this station over the bump
        r = np.where((u > 0) & (u < 1), b["height"] * 0.5 * (1 - np.cos(2 * pi * u)), 0.0)
        rd = np.gradient(r) * FS
        c = c_t + (c_d if i in dampers else 0.0)
        y = yd = 0.0
        ys, yds = np.zeros(n), np.zeros(n)
        hit_t, hit_v = [], []
        in_stop = False
        for j in range(n):
            ft = k_t * (y - r[j]) + c_t * (yd - rd[j])
            fd = (c - c_t) * yd
            ydd = (-ks * y - ft - fd) / m
            yd += ydd / FS
            y += yd / FS
            if y > stop:
                if not in_stop and yd > 0:
                    hit_t.append(j)
                    hit_v.append(yd)
                y, yd = stop, -0.4 * yd
                in_stop = True
            elif y < stop - 0.005:
                in_stop = False
            ys[j], yds[j] = y, yd
        pos = (x, P("positions", "bump_z"))
        if hit_t:
            f = np.zeros(n)
            for j, vv in zip(hit_t, hit_v):
                C.place(f, strike_bank.pick(vv), j, 1.0)
            sig = BD["arm"].respond(f, "tip") + BD["hull"].respond(f * 0.3, "drive")
            sig += 2e-6 * DIRECT * np.convolve(f, C.hf_grains()[i % 8])[:n] / 50
            _emit(scene, out, "bump_stop", sig, pos, side)
        if i in dampers:
            g = P("suspension", "damper_flow_gain")
            flow = C.bandnoise(n, 1200, 6000, rng) * np.abs(yds) ** 1.5 * 0.05 * g * DIRECT
            knock = np.zeros(n)
            zc = np.nonzero(np.diff(np.sign(yds)) != 0)[0]
            for j in zc:
                acc = abs((yds[min(j + 48, n - 1)] - yds[max(j - 48, 0)]) * FS / 96)
                if acc > 2.0:
                    C.place(knock, C.hc_pulse(5.0, 2e9, 1.5, 0.5, min(acc * 0.01, 1.0)), j, 1.0)
            sig = flow + BD["hull"].respond(knock * 0.5, "drive")
            _emit(scene, out, "ht90", sig, (x, P("positions", "ht90_z")), side)
        scene.stems.setdefault("max_travel_m", 0)
        scene.stems["max_travel_m"] = max(scene.stems["max_travel_m"], float(ys.max()))


def render(scene: Scene) -> np.ndarray:
    n = len(scene.speed)
    out = np.zeros((n, 2))
    for side in ("L", "R"):
        render_side(scene, side, out)
    fade = int(0.25 * FS)
    w = np.ones(n)
    w[:fade] = np.linspace(0, 1, fade)
    w[-fade:] = np.linspace(1, 0, fade)
    return out * w[:, None]


def _db(x) -> float:
    return float(10 * np.log10(np.mean(np.asarray(x) ** 2) / 4e-10 + 1e-30))


def _groups(sig: dict) -> dict:
    """Sources grouped as in the work memo: wheel joints, top run, rest."""
    g = {}
    for k, v in sig.items():
        key = "wheel_joints" if k.startswith("wheel") else "top_run_on_wheels" if k.startswith("top") else k
        g[key] = g.get(key, 0) + v
    return g


def constant(kmh: float, dur: float) -> np.ndarray:
    return np.full(int(dur * FS), kmh * KMH)


def ramp(k0: float, k1: float, dur: float) -> np.ndarray:
    return np.linspace(k0, k1, int(dur * FS)) * KMH


def write_all(quick: bool = False, out_dir: Path | None = None):
    global OUT
    if out_dir is not None:
        OUT = out_dir
    OUT.mkdir(parents=True, exist_ok=True)
    jobs = []
    if quick:
        jobs.append(("test_concrete_15kmh", Scene(2.0, constant(15, 2.0), "concrete")))
    else:
        for g in ("concrete", "gravel", "soil", "mud"):
            for kmh in (5, 15, 30):
                jobs.append((f"track_{g}_{kmh:02d}kmh", Scene(8.0, constant(kmh, 8.0), g, seed=kmh)))
        # 2026-12-17 review v2 (T3): track-only exterior files at 27, 33, 40 km/h
        for kmh in (27, 33, 40):
            jobs.append((f"track_concrete_{kmh:02d}kmh", Scene(8.0, constant(kmh, 8.0), "concrete", seed=kmh)))
        jobs.append(("track_concrete_ramp_0-40kmh", Scene(14.0, ramp(0.5, 40, 14.0), "concrete", seed=3)))
        jobs.append(("track_concrete_10kmh_bump", Scene(5.0, constant(10, 5.0), "concrete", seed=5,
                                                        bump={"x0": 1.4, "height": 0.20,
                                                              "length": 0.7})))
    raw = {}
    for name, sc in jobs:
        raw[name] = (render(sc), sc)
        print(name, "Leq", round(_db(sc.mono), 1), flush=True)
    # one common gain for all files, so loudness compares between files
    peak = max(np.abs(x).max() for x, _ in raw.values())
    gain = 10 ** (-1 / 20) / peak
    report = {"common_gain_dbfs_per_pa": round(20 * np.log10(gain), 2),
              "steps": sorted(STEPS), "provisional_trim_db": P("level", "provisional_trim_db") if "trim" in STEPS else 0.0,
              "listener_vehicle_m": [round(float(v), 3) for v in _listener()],
              "level_definition": "leq_db_spl = 10 log10(mean(p^2)/p0^2) of the pressure at the listener point "
                                  "(all sources and both tracks summed as signals, before panning); "
                                  "sources_db_spl: each source name summed over both tracks as a signal",
              "files": {}}
    for name, (x, sc) in raw.items():
        wavfile.write(OUT / f"{name}.wav", FS, (x * gain * 32767).astype(np.int16))
        groups = _groups(sc.sig)
        report["files"][name] = {
            "peak_pa": round(float(np.abs(sc.mono).max()), 4),
            "leq_db_spl": round(_db(sc.mono), 1),
            "stereo_channel_mean_db_spl": round(float(10 * np.log10((x ** 2).mean() / 4e-10)), 1),
            "groups_db_spl": {k: round(_db(v), 1) for k, v in sorted(groups.items(), key=lambda kv: -_db(kv[1]))},
            "sources_db_spl": {k: round(_db(v), 1) for k, v in sc.sig.items()},
            "sources_rms_pa": {k: round(float(np.sqrt((v ** 2).mean())), 5) for k, v in sc.sig.items()},
            **({"max_travel_m": round(sc.stems["max_travel_m"], 4)} if "max_travel_m" in sc.stems else {}),
        }
    (OUT / "render_report.json").write_text(json.dumps(report, indent=1, ensure_ascii=False), encoding="utf-8")
    return report


if __name__ == "__main__":
    od = next((Path(a.split("=", 1)[1]) for a in sys.argv if a.startswith("--out=")), None)
    write_all(quick="--quick" in sys.argv, out_dir=od)
