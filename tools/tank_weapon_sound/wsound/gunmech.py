"""Gun mechanical sequence (design doc 7.3) by modal synthesis.

Order (doc 7.3): shot -> recoil (hydraulic buffer flow noise) -> run-out ->
semi-automatic breech opens (wedge clang) -> case ejected, hits the deflector,
drops on the turret floor, bounces and rolls -> loader takes the next round
from the rack and rams it -> rim trips the extractors, breech closes ->
loader's safety switch.

Recoil dynamics (one degree of freedom, recoiling mass m):
  free recoil momentum  I = m_p v0 + m_c beta v0           (beta = gas_velocity_factor)
  after the muzzle brake E_r = (1 - 0.70) I^2 / 2m           (recoil_share, Tigerfibel)
  buffer: constant throttling force F_b = 0.25/0.30 * E_r / s over the stroke s
  recuperator: F_rec(x) = F_rec0 (1 + (k - 1) x / s)         (55 at, compression k)
  run-out: m x'' = -F_rec(x) + c v^2 (counter-recoil throttling, terminal speed
           runout_speed) and a stronger buffer in the last runout_buffer metres.
Throttle jet: dp = F_b / A_piston, U_j = sqrt(2 dp / rho_oil), orifice area
A_o = A_piston v / (Cd U_j), flow-noise force rms = frac * dp * A_o, centre
frequency 0.2 U_j / d_o (Strouhal 0.2, d_o = orifice hydraulic diameter).
"""
from __future__ import annotations

import math

import numpy as np

from . import modal
from .dsp import hertz_duration, hertz_pulse, svf_noise
from . import layout
from .params import FS, P, YC

RHO_OIL = 870.0


def _g(key):
    return P("gun", key)


def recoil_sim(ammo="Pzgr39", t_end=2.0, dt=1.0 / FS):
    a = P("ammo", ammo)
    m = _g("recoil_mass")
    I = a["projectile_mass"]["value"] * a["v0"]["value"] + \
        a["charge_mass"]["value"] * _g("gas_velocity_factor") * a["v0"]["value"]
    share = _g("recoil_share")
    E_free = I ** 2 / (2 * m)
    E_r = (1 - share[0]) * E_free
    v_r = math.sqrt(2 * E_r / m)
    s = _g("recoil_length")
    F_rec0 = _g("recup_pressure") * _g("recup_area")
    k = _g("recup_compression")
    E_rec = F_rec0 * s * (1 + (k - 1) / 2)
    F_b = max(E_r - E_rec, 0.0) / s                   # buffer takes the rest over the stroke
    tb = _g("barrel_time")
    n = int(t_end * FS)
    x = np.zeros(n); v = np.zeros(n); Fb = np.zeros(n); Fr = np.zeros(n)
    phase = np.zeros(n, int)                          # 0 shot, 1 recoil, 2 run-out, 3 in battery
    xi, vi, ph = 0.0, 0.0, 0
    # counter-recoil throttling coefficient for the terminal speed
    v_ro = _g("runout_speed")
    c_ro = F_rec0 * (1 + (k - 1) * 0.5) / v_ro ** 2
    t_battery = None
    for i in range(n):
        t = i * dt
        frec = F_rec0 * (1 + (k - 1) * max(xi, 0) / s)
        if ph == 0:                                    # gas acceleration, smooth ramp to v_r
            u = min(t / (tb * 1.6), 1.0)
            vi = v_r * (3 * u ** 2 - 2 * u ** 3)
            fb = 0.0
            if u >= 1.0:
                ph = 1
        elif ph == 1:
            fb = F_b
            acc = -(fb + frec) / m
            vi += acc * dt
            if vi <= 0:
                vi, ph = 0.0, 2
        elif ph == 2:
            fb = 0.0
            sp = -vi
            c = c_ro
            if xi < _g("runout_buffer"):
                # last part: strong throttling so it arrives at battery_speed
                c = (frec) / max(_g("battery_speed"), 1e-3) ** 2
            drag = c * sp * sp
            fb = drag
            acc = (-frec + drag) / m
            vi += acc * dt
            if xi <= 0:
                ph = 3
                t_battery = t
                v_hit = -vi
                xi, vi = 0.0, 0.0
        else:
            fb = 0.0
            frec = F_rec0
            vi = 0.0
        xi += vi * dt if ph in (0, 1, 2) else 0.0
        x[i], v[i], Fb[i], Fr[i], phase[i] = xi, vi, fb, frec, ph
    t_stop = float(np.argmax(phase >= 2) / FS)
    return {"x": x, "v": v, "F_buffer": Fb, "F_recup": Fr, "phase": phase, "v_recoil": v_r,
            "E_free": E_free, "E_recoil": E_r, "F_buffer_const": F_b, "F_rec0": F_rec0,
            "t_recoil_end": t_stop, "t_battery": t_battery, "v_battery": v_hit if t_battery else None,
            "I_free": I, "max_x": float(x.max())}


# ---------------------------------------------------------------- bodies
def _bodies(seed=0):
    rng = np.random.default_rng(seed)
    B = {}
    wedge = modal.thick_plate_modes(0.26, 0.20, 0.10, f_max=12000)
    ring = []
    for a_, b_ in [(0.32, 0.35), (0.32, 0.35), (0.32, 0.32), (0.32, 0.32)]:
        ring.append(modal.thick_plate_modes(a_, b_, 0.07, f_max=12000, n_max=12))
    parts = [(wedge[0], wedge[1], wedge[2], 0.0015)] + [(f, M, r, 0.0015) for f, M, r in ring]
    B["breech"] = modal.Bank.assemble("breech", parts, seed=1)
    B["cradle"] = modal.Bank.box("cradle", (1.5, 0.35, 0.35), 0.015, 0.004, seed=2)
    bf, bM, br = modal.tube_beam_modes(P("gun", "tube_length"), 0.10, 0.044)
    B["barrel"] = modal.Bank("barrel", bf, bM, br * P("gun", "barrel_interior_gain"), P("gun", "barrel_eta"))
    fp = P("gun", "floor_plate")
    ff, fM, fr = modal.plate_modes(fp[0], fp[1], fp[2], 9000, 40, rng)
    B["floor"] = modal.Bank("floor", ff, fM, fr, 0.01)                  # rubber mat / crew / ammo: damped
    dp_ = P("gun", "deflector_plate")
    df, dM, dr = modal.plate_modes(dp_[0], dp_[1], dp_[2], 9000, 40, rng)
    B["deflector"] = modal.Bank("deflector", df, dM, dr, 0.006)
    cf, cM, cr = modal.shell_modes(P("gun", "case_radius"), P("gun", "case_wall"), P("gun", "case_length"),
                                   "brass" if P("gun", "case_material") == "brass" else "steel")
    # 2026-12-23: the thin shell also loses what it radiates (rho c sigma S / (w m)); without that the
    # ringing case gave off more energy than the impacts put in
    shell = 2 * math.pi * P("gun", "case_radius") * P("gun", "case_length") * P("gun", "case_wall") * modal.MAT[
        "brass" if P("gun", "case_material") == "brass" else "steel"][2]
    B["case"] = modal.Bank("case", cf, cM, cr, 0.0012 + modal.RHO_C * 2 * math.pi * cr ** 2 / (2 * math.pi * cf * shell))
    rf, rM, rr = modal.plate_modes(0.22, 0.10, 0.002, 9000, 25, rng)
    B["rack"] = modal.Bank("rack", rf, rM, rr, 0.01)
    sf, sM, sr = modal.plate_modes(0.06, 0.04, 0.001, 12000, 12, rng)
    B["switch"] = modal.Bank("switch", sf, sM, sr, 0.02)
    # 2026-12-23: these bodies stand free in the turret, and the cabin model takes Pa*m of a free point source:
    # 4 pi instead of the 2 pi of modal.py (as tank_drivetrain_sound Bank.box space = 4)
    for bank in B.values():
        bank.rad = bank.rad / math.sqrt(2)
    return B


_ZG = P("positions", "muzzle")[2]          # 射線高(2026-12-17 から共通座標の 2.195 m。旧 2.25 の直書きをやめた)

# 車内の点は vehicle_frame.yaml の weapon_interior から(wsound/layout.py、2026-12-17。座標の直書きをやめた)
POSITIONS = {
    "breech": layout.point("breech_face"),
    "cradle": layout.point("cradle"),
    "barrel_breech_end": layout.point("barrel_breech_end"),
    "floor": layout.point("case_floor"),
    "deflector": layout.point("deflector"),
    "case": layout.point("case_floor"),
    "rack": layout.point("ammo_rack"),
    "switch": layout.point("safety_switch"),
    "breech_gas": layout.point("breech_face"),
}
# gunmech の音源名 -> weapon_interior の点の名前(interior_sources.json 用)
SOURCE_POINT = {"breech": "breech_face", "cradle": "cradle", "barrel": "barrel_breech_end", "floor": "case_floor",
                "deflector": "deflector", "case": "case_floor", "rack": "ammo_rack", "switch": "safety_switch",
                "breech_gas": "breech_face"}


def sequence(ammo="Pzgr39", dur=6.0, seed=3):
    """Return (sources: name -> Pa*m at 1 m, positions, events, recoil dict,
    trunnion force [N] for armor.py)."""
    n = int(dur * FS)
    rng = np.random.default_rng(seed)
    rc = recoil_sim(ammo, t_end=min(dur, 2.5))
    B = _bodies(seed)
    F = {k: {} for k in B}                            # bank -> {point: force}

    cap_frac = P("gun", "vib_energy_frac")
    caps = []

    def add(bank, point, t0, J, tc, ke=None):
        """Half-sine impulse J [N s], contact time tc. If ke (impact kinetic
        energy [J]) is given, the modal energy the pulse puts into the bank is
        limited to cap_frac * ke: point-impulse modal sums over-predict the
        vibration of light shells (local compliance stretches the contact)."""
        if ke is not None:
            bk = B[bank]
            g = bk.point(point)
            x = bk.f * tc
            S = np.abs(np.cos(np.pi * x) / np.maximum(np.abs(1 - 4 * x * x), 1e-3))
            E_mod = float(np.sum(bk.M * (J * g * S) ** 2) / 2)
            lim = cap_frac * ke
            if E_mod > lim:
                k = math.sqrt(lim / E_mod)
                caps.append((bank, point, round(t0, 3), round(20 * math.log10(k), 1)))
                J *= k
        arr = F[bank].setdefault(point, np.zeros(n))
        hertz_pulse(arr, t0, J, tc)

    ev = {}
    # --- shot: dynamic load on breech ring and barrel (projectile engraving, exit)
    ev["shot"] = 0.0
    add("breech", "chamber", 0.002, 60.0, 0.4e-3)                     # provisional effective modal impulse
    add("barrel", "exit", _g("barrel_time"), 200.0, 0.3e-3)           # projectile leaves, barrel whips
    add("cradle", "trunnion", 0.002, 40.0, 1.0e-3)
    # --- buffer flow noise into the cradle
    nr = len(rc["v"])
    vv = np.zeros(n); vv[:nr] = rc["v"]
    Fb = np.zeros(n); Fb[:nr] = rc["F_buffer"]
    A_p = _g("buffer_piston_area")
    dp = Fb / A_p
    Uj = np.sqrt(2 * np.maximum(dp, 0) / RHO_OIL)
    Ao = np.where(Uj > 1, A_p * np.abs(vv) / (_g("orifice_cd") * np.maximum(Uj, 1)), 0.0)
    d_o = np.sqrt(4 * Ao / math.pi)
    fc = np.where(d_o > 1e-4, 0.2 * Uj / np.maximum(d_o, 1e-4), 2000.0)
    fc = np.clip(fc, 300, 9000)
    frms = _g("orifice_noise_frac") * dp * Ao
    flow = svf_noise(frms, fc, 1.2, seed + 10)
    flow += svf_noise(frms * 0.5, np.clip(fc * 3.5, 500, 15000), 0.8, seed + 11)  # cavitation, higher
    F["cradle"]["buffer"] = flow
    # run-out throttling (weaker jet, back-flow)
    ro = (np.arange(n) < nr)
    ph = np.zeros(n, int); ph[:nr] = rc["phase"]
    dro = np.where(ph == 2, Fb, 0.0)
    flow2 = svf_noise(0.03 * dro * 1e-4, 900.0, 1.0, seed + 12)
    F["cradle"]["buffer"] += flow2
    # --- in battery: thump
    tb = rc["t_battery"] or 1.0
    ev["battery"] = tb
    vb = rc["v_battery"] or 0.15
    mr = _g("recoil_mass")
    add("cradle", "stop", tb, mr * vb * 1.2, hertz_duration(mr, 0.5, vb), 0.5 * mr * vb ** 2)
    add("breech", "stop", tb, mr * vb * 0.15, hertz_duration(mr, 0.5, vb), 0.5 * mr * vb ** 2 * 0.3)
    # --- breech opens shortly before battery (cam): wedge drop and clang
    idx_open = np.where((ph == 2) & (np.r_[rc["x"], np.zeros(n - nr)] <= _g("open_at_runout")))[0]
    t_open = float(idx_open[0] / FS) if len(idx_open) else tb - 0.05
    mw, vw = _g("wedge_mass"), _g("wedge_open_speed")
    t_clang = t_open + 0.13 / max(vw, 0.1) * 1.3
    ev["breech_open"] = t_clang
    add("breech", "wedge_stop", t_clang, mw * vw * 1.3, hertz_duration(mw, 0.03, vw), 0.5 * mw * vw ** 2)
    add("cradle", "wedge_stop", t_clang, mw * vw * 0.4, hertz_duration(mw, 0.03, vw), 0.5 * mw * vw ** 2 * 0.3)
    # extractor kick and residual gas puff
    mc, ve = _g("case_mass"), _g("eject_speed")
    t_ej = t_clang + 0.012
    ev["eject"] = t_ej
    add("breech", "extractor", t_ej, mc * ve * 1.1, hertz_duration(0.5, 0.005, ve), 0.5 * mc * ve ** 2)
    add("case", "rim", t_ej, mc * ve * 0.6, hertz_duration(0.5, 0.005, ve, "brass", "steel"), 0.5 * mc * ve ** 2)
    tt = np.arange(n) / FS - t_ej
    gas = np.where(tt > 0, np.exp(-np.maximum(tt, 0) / 0.05), 0.0)
    gas_sig = svf_noise(gas * 1.0, 700.0, 0.7, seed + 13)            # Pa*m, provisional
    # --- case flight: deflector, then floor bounces and roll
    t_def = t_ej + _g("deflector_dist") / ve
    ev["deflector"] = t_def
    e = _g("case_restitution")
    add("deflector", "case", t_def, mc * ve * (1 + e), hertz_duration(mc, 0.05, ve, "brass", "steel"), 0.5 * mc * ve ** 2)
    add("case", "body", t_def, mc * ve * (1 + e) * 0.5, hertz_duration(mc, 0.05, ve, "brass", "steel"), 0.5 * mc * ve ** 2)
    vz = math.sqrt(2 * 9.81 * _g("floor_drop"))
    t = t_def + math.sqrt(2 * _g("floor_drop") / 9.81)
    ev["floor"] = t
    k_b = 0
    while vz > 0.08 and t < dur - 0.1:
        side = "rim" if k_b % 2 == 0 else "body"
        R = 0.005 if side == "rim" else 0.05
        J = mc * vz * (1 + e)
        add("floor", f"case{k_b % 3}", t, J, hertz_duration(mc / 2, R, vz, "brass", "steel"), 0.5 * mc * vz ** 2)
        add("case", side, t, J * 0.7, hertz_duration(mc / 2, R, vz, "brass", "steel"), 0.5 * mc * vz ** 2)
        vz *= e * rng.uniform(0.85, 1.1)
        t += 2 * vz / 9.81
        k_b += 1
    # rolling: rough contact micro-impacts, rate ~ speed / roughness length
    t_roll0, t_roll1 = t, min(t + 1.1, dur - 0.1)
    tr_ = t_roll0
    while tr_ < t_roll1:
        u = (tr_ - t_roll0) / (t_roll1 - t_roll0)
        sp = 0.5 * (1 - u) + 0.02
        J = mc * 0.004 * sp * rng.exponential(1.0)
        add("floor", "roll", tr_, J, 0.15e-3, 0.5 * mc * (sp * 0.05) ** 2)
        add("case", "roll", tr_, J * 1.5, 0.15e-3, 0.5 * mc * (sp * 0.05) ** 2)
        tr_ += rng.exponential(0.002 / sp * 0.5) + 1e-4
    # --- loading
    t_rack = _g("load_rack_t")
    ev["rack"] = t_rack
    add("rack", "clip", t_rack, 0.6, 0.1e-3, 0.3)
    add("rack", "clip", t_rack + 0.18, 0.4, 0.1e-3, 0.15)
    t_push = _g("load_push_t")
    d_push = _g("load_push_dur")
    ev["push"] = t_push
    mR = _g("round_mass")
    tt = np.arange(n) / FS
    env = np.where((tt > t_push) & (tt < t_push + d_push), np.sin(np.pi * (tt - t_push) / d_push), 0.0)
    fric = _g("slide_mu") * mR * 9.81
    scrape = svf_noise(env * fric * 0.08, 2500.0, 0.6, seed + 14)
    F["breech"]["slide"] = scrape
    F["case"]["slide"] = svf_noise(env * fric * 0.05, 1800.0, 0.5, seed + 15)
    # tray contact at the start of the push
    add("breech", "tray", t_push, mR * 0.5 * 1.2, hertz_duration(mR, 0.05, 0.5, "brass", "steel"), 0.5 * mR * 0.25)
    t_close = t_push + d_push
    vc = _g("wedge_close_speed")
    ev["rim_seat"] = t_close
    add("breech", "extractor", t_close, mR * 2.0 * 0.2, hertz_duration(mR, 0.005, 2.0, "brass", "steel"), 0.5 * mR * 0.4 ** 2)
    add("case", "rim", t_close, mR * 2.0 * 0.05, hertz_duration(mR, 0.005, 2.0, "brass", "steel"), 0.5 * mR * 0.4 ** 2)
    t_cl = t_close + 0.025
    ev["breech_close"] = t_cl
    add("breech", "wedge_top", t_cl, mw * vc * 1.25, hertz_duration(mw, 0.03, vc), 0.5 * mw * vc ** 2)
    add("cradle", "wedge_top", t_cl, mw * vc * 0.35, hertz_duration(mw, 0.03, vc), 0.5 * mw * vc ** 2 * 0.3)
    t_sw = t_cl + _g("safety_switch_t")
    ev["safety_switch"] = t_sw
    add("switch", "toggle", t_sw, 0.05, 0.05e-3, 0.02)
    add("switch", "toggle", t_sw + 0.004, 0.03, 0.05e-3, 0.01)

    src = {}
    for name, bank in B.items():
        if F[name]:
            src[name] = bank.respond(F[name], n)
    src["breech_gas"] = gas_sig
    # trunnion force for armor.py (recoil reaction + stop thump), N
    Ftr = np.zeros(n)
    Ftr[:nr] = rc["F_buffer"] + np.where(rc["phase"] < 3, rc["F_recup"], 0.0)
    pos = {k: POSITIONS[k if k in POSITIONS else "breech"] for k in src}
    pos["barrel"] = POSITIONS["barrel_breech_end"]
    ev["_caps"] = caps
    return src, pos, ev, rc, Ftr
