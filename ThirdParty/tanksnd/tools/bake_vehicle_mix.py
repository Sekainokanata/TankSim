"""Bake the settings of the whole-vehicle mix for the C++ library (tanksnd_vehicle_*).

    python3 tools/bake_vehicle_mix.py      -> data/vehicle_mix.json

Reads (never writes): tank_common/vehicle_frame.yaml, tank_interior_sound/params/interior.yaml
(with the frame's positions, isound.params), tank_propagation_sound/params/propagation.yaml,
tank_track_sound/track_sound/params/track_sound.yaml, and the engine v1 cycle
(tank_engine_v1/sound/engine_sound.py). What is baked:

  engine_mounts    T_eng -> forces on the firewall and floor (isound.sources.engine, 1)
  gearbox_mounts   high-pass and all-pass per point of the mount force (isound.sources.mount_filters)
  engine_support   the engine body's vibration through its supports (isound.sources.engine_support_forces)
  track_structure  station / sprocket forces -> side plates and front plate (isound.sources.track)
  hull_shake       acceleration of the hull -> pressure at the driver's ears, by the modes of the room (room_shake)
  engine_block     dp/dt of the 12 cylinder pressures: one cylinder's dp/dphi over the 720 deg
                   cycle (engine v1's closed cycle), and the rms of the 12-cylinder sum after the
                   150 Hz / 5 kHz filters, so the C++ can hold the empirical level law
                   (isound.sources.engine, 3) at every speed and load
  emitters         the exterior sources summed into about 20 emitters, with the leak gains of
                   tprop.sources and auxsound.render.ROUTE
  interior         which source goes to which point of the baked interior bank
  head             two-ear listener (tprop.ear; until an HRTF plugin takes over)
"""
import json
import math
import sys

import numpy as np
import yaml
from pathlib import Path
from pyroot import PY_ROOT  # noqa: E402

sys.dont_write_bytecode = True
HERE = Path(__file__).resolve().parents[1]
FS = 48000
RPMS = [600.0, 800.0, 1200.0, 1600.0, 2000.0, 2500.0, 3000.0]
LOADS = [0.0, 0.5, 1.0]
STEP = 0.5                      # deg


def _isound():
    sys.path.insert(0, str(PY_ROOT / "tank_interior_sound"))
    from isound.params import P, frame
    return P, frame()


def _cycle():
    sys.path.insert(0, str(PY_ROOT / "tank_engine_v1" / "sound"))
    import engine_sound as ES
    p = ES.load_params()
    return ES, p, ES.Cycle(p)


def cylinder_pressure(p, cyc, rpm, p_ivc):
    """p(phi) on phi = -360 .. 360 deg (0 = firing TDC), IVC -> EVO as Cycle.closed_cycle; after EVO
    the blowdown and the gas exchange are smooth ramps (they carry little above 150 Hz)."""
    n = int(round(720 / STEP))
    phi = -360 + STEP * np.arange(n)
    pr = np.zeros(n)
    v = cyc.volume(cyc.ivc)
    q = cyc.eta * p_ivc * v / (cyc.R * cyc.t_ivc) / cyc.afr * cyc.lhv
    start, dur = -cyc.advance(rpm) + cyc.delay, cyc.burn0 + cyc.burn1 * rpm / 1000.0
    a, pc = cyc.ivc, p_ivc
    i0 = int(round((cyc.ivc + 360) / STEP))
    i1 = int(round((cyc.evo + 360) / STEP))
    pr[i0] = pc
    for i in range(i0, i1):
        dq = q * (cyc.wiebe(a + STEP, start, dur) - cyc.wiebe(a, start, dur))
        v0, v1 = cyc.volume(a), cyc.volume(a + STEP)
        pc += ((cyc.g - 1.0) * dq - cyc.g * pc * (v1 - v0)) / (0.5 * (v0 + v1))
        a += STEP
        pr[i + 1] = pc

    def ramp(phi0, width, frm, to, at):
        x = np.clip((at - phi0) / width, 0, 1)
        return frm + (to - frm) * 0.5 * (1 - np.cos(np.pi * x))
    k = np.arange(i1 + 1, i0 + n)                     # EVO .. next IVC
    ang = -360 + STEP * k
    g = ramp(cyc.evo, 60.0, pc, cyc.p_back, ang) + ramp(cyc.ivc + 720 - 220.0, 80.0, 0.0, p_ivc - cyc.p_back, ang)
    pr[k % n] = g
    return phi, pr


def engine_block(P):
    ES, p, cyc = _cycle()
    from scipy.signal import butter, sosfilt
    sig0, sig1 = p["variation.heat_sigma_no_load"], p["variation.heat_sigma_full_load"]
    hp = butter(2, 150.0, "high", fs=FS, output="sos")
    lp = butter(2, 5000.0, fs=FS, output="sos")
    tab, rms = [], []
    rng = np.random.default_rng(1)
    for rpm in RPMS:
        p0 = cyc.noload_intake(rpm)
        for load in LOADS:
            _, pr = cylinder_pressure(p, cyc, rpm, p0 + load * (cyc.p_full - p0))
            d = (np.roll(pr, -1) - np.roll(pr, 1)) / (2 * STEP)            # Pa per degree
            # the C++ reads the table with linear interpolation and gives every cycle its own
            # size 1 + sigma N: the same here for the rms
            n = 4 * FS
            th = np.arange(n) * rpm * 6.0 / FS
            x = np.zeros(n)
            for c in range(12):
                a = th + 60.0 * c + 360.0
                cyc_no = (a // 720.0).astype(int)
                u = (a % 720.0) / STEP
                i = u.astype(int)
                f = u - i
                amp = 1 + (sig0 + load * (sig1 - sig0)) * rng.standard_normal(cyc_no.max() + 1)
                x += amp[cyc_no] * (d[i % len(d)] * (1 - f) + d[(i + 1) % len(d)] * f)
            y = sosfilt(lp, sosfilt(hp, x * rpm * 6.0))
            tab.append([float(f"{v:.5g}") for v in d])
            rms.append(float(np.sqrt(np.mean(y[FS // 2:] ** 2))))
    return {"about": "dp/dphi [Pa/deg] of one cylinder, phi = -360 + step*i (0 = firing TDC), row = rpm index * loads + load index",
            "rpm": RPMS, "load": LOADS, "step_deg": STEP, "dpdphi": tab, "rms_pa_per_s": rms,
            "sigma_no_load": sig0, "sigma_full_load": sig1, "hp_hz": 150.0, "lp_hz": 5000.0,
            "level_db_1m_2500rpm_full": P("engine_bay", "engine_radiation_db_at_1m")}


TRACK_GROUPS = {        # exterior emitters per side (the C++ track sources in grouped mode)
    "front": ["sprocket", "touchdown", "wheels_front", "scrape", "bump_stop1", "bump_stop2", "bump_stop3", "ht90_front"],
    "mid": ["wheels_mid", "hull", "rub", "bump_stop4", "bump_stop5", "bump_stop6"],
    "rear": ["idler", "wheels_rear", "suction", "bump_stop7", "bump_stop8", "ht90_rear"],
}
TRACK_BY_X = ["slap", "grains"]       # their station is drawn from the seed: the emitter nearest in X
INT_DRIVE = ["gearbox_case", "steering_case", "brake_L", "brake_R", "linkage", "hydraulics", "main_clutch",
             "coupling_L", "coupling_R"]


def emitters(F, prop):
    from isound.params import P
    leak = prop["leaks"]

    def pos(v):
        if isinstance(v, str) and v.startswith("@"):
            k = v[1:].split(".")
            return float(F.value(*k))
        return float(v)
    cab, bay = leak["cabin"], leak["engine_bay"]
    ed = [list(map(float, q)) for q in F.value("engine_deck", "exhaust_outlets")]
    out = [
        {"name": "exhaust_L", "group": "engine", "kind": "exhaust", "hull": "exhaust_L", "pos": ed[0],
         "members": [{"part": "engine", "source": "exhaust_L"}]},
        {"name": "exhaust_R", "group": "engine", "kind": "exhaust", "hull": "exhaust_R", "pos": ed[1],
         "members": [{"part": "engine", "source": "exhaust_R"}]},
        {"name": "intake", "group": "engine", "kind": "grille", "hull": "intake",
         "pos": list(map(float, F.value("engine_deck", "intake_grille"))),
         "members": [{"part": "engine", "source": "intake"}]},
        {"name": "fan_L", "group": "aux", "kind": "grille", "hull": "fan_L_front",
         "members": [{"part": "aux", "source": "fan1_outlet"}, {"part": "aux", "source": "fan2_outlet"}]},
        {"name": "fan_R", "group": "aux", "kind": "grille", "hull": "fan_R_front",
         "members": [{"part": "aux", "source": "fan3_outlet"}, {"part": "aux", "source": "fan4_outlet"}]},
        {"name": "fan_inlet_L", "group": "aux", "kind": "grille", "hull": "fan_L_front",
         "members": [{"part": "aux", "source": "fan_inlet_L"}]},
        {"name": "fan_inlet_R", "group": "aux", "kind": "grille", "hull": "fan_R_front",
         "members": [{"part": "aux", "source": "fan_inlet_R"}]},
    ]
    hull = {"front": "sprocket", "mid": "track_side", "rear": "idler"}
    for sd in ("L", "R"):
        for part, names in TRACK_GROUPS.items():
            main = {"front": "wheels_front", "mid": "wheels_mid", "rear": "wheels_rear"}[part]
            e = {"name": f"track_{part}_{sd}", "group": "track", "kind": "omni", "hull": f"{hull[part]}_{sd}",
                 "pos_of": main, "members": [{"part": f"track_{sd}", "source": n} for n in names]}
            e["by_x"] = [{"part": f"track_{sd}", "source": n} for n in TRACK_BY_X]
            out.append(e)
    out += [
        {"name": "final_drive_L", "group": "drivetrain", "kind": "omni", "hull": "sprocket_L",
         "members": [{"part": "drivetrain", "source": "final_drive_L"}]},
        {"name": "final_drive_R", "group": "drivetrain", "kind": "omni", "hull": "sprocket_R",
         "members": [{"part": "drivetrain", "source": "final_drive_R"}]},
        {"name": "hull_front", "group": "drivetrain", "kind": "omni", "hull": "transmission_front",
         "members": [{"part": "drivetrain", "source": "hull_front"}]},
        {"name": "turret", "group": "aux", "kind": "omni", "hull": "", "pos_of": "turret_shell",
         "members": [{"part": "aux", "source": n} for n in ("turret_ring", "turret_shell", "smoke_fan_outlet")]},
        # engine_block takes the place of tprop's valve-train stand-in in the engine-bay leak
        {"name": "engine_bay_leak", "group": "aux", "kind": "grille", "hull": "", "pos": [pos(v) for v in bay["position"]],
         "gain_db": bay["gain_db"], "lowpass_hz": bay["lowpass_hz"],
         "members": [{"part": "aux", "source": "fan_gearbox"}, {"part": "aux", "source": "generator"},
                     {"part": "engine", "source": "engine_block"}]},
        # start by hand (2026-12-30): the flywheel starter through the opening of the hand crank in the rear plate. The dish that
        # holds the crank covers it; 10 cm2 of gaps are open (estimated). Reverberant bay, half space: gain^2 = 2 A / R
        {"name": "hand_crank_port", "group": "engine", "kind": "omni", "hull": "",
         "pos": [float(F.value("hull", "rear_plate_x")) - 0.10, 0.0, 0.865],
         "gain_db": round(10 * math.log10(2 * 0.0010 * (1 - P("engine_bay", "alpha")) / (P("engine_bay", "surface") * P("engine_bay", "alpha"))), 1),
         "lowpass_hz": 12000, "members": [{"part": "engine", "source": "hand_starter"}]},
        {"name": "cabin_leak", "group": "drivetrain", "kind": "omni", "hull": "", "pos": [pos(v) for v in cab["position"]],
         "gain_db": cab["gain_db"], "lowpass_hz": cab["lowpass_hz"],
         "members": [{"part": "drivetrain", "source": n} for n in INT_DRIVE]
         + [{"part": "aux", "source": n} for n in ("traverse_pump", "traverse_gearbox", "handwheel")]
         + [{"part": "aux", "source": "smoke_fan_inlet", "gain_db": 5.0}]},      # ROUTE: -30 dB against -35
    ]
    return out


def _sources():
    from isound import sources as S
    return S


def gearbox_mounts():
    """isound.sources.mount_filters (2026-12-23): high-pass at the cases' first wall mode, then an
    all-pass chain and the gain per mount."""
    hp, aps, g = _sources().mount_filters()
    return {"hp_sos": hp.tolist(),
            "points": [{"name": f"gearbox_mount{i}", "gain": g, "allpass_sos": [] if a is None else a.tolist()}
                       for i, a in enumerate(aps)]}


def engine_support():
    """isound.sources.engine_support_forces (2026-12-23): the block signal -> high pass, one-pole low pass
    (hp_sos, lp_a) -> x gain: the ring on the firewall, and each rear post through its all-pass chain."""
    S = _sources()
    g_f, a, aps, g_r = S.support_filters()
    return {"hp_sos": S.body_highpass().tolist(), "lp_a": a, "ring": {"name": "engine_support_ring", "gain": g_f},
            "posts": [{"name": f"engine_support_post{i}", "gain": g_r, "allpass_sos": ap.tolist()} for i, ap in enumerate(aps)]}


def interior_map():
    m = [{"part": "engine", "source": n, "rep": n, "group": "engine"} for n in ("exhaust_L", "exhaust_R", "intake", "engine_block")]
    m += [{"part": "drivetrain", "source": n, "rep": n, "group": "drivetrain"}
          for n in INT_DRIVE + ["final_drive_L", "final_drive_R", "hull_front"]]
    m += [{"part": "aux", "source": n, "rep": n, "group": "aux"}
          for n in ("fan1_outlet", "fan2_outlet", "fan3_outlet", "fan4_outlet", "fan_inlet_L", "fan_inlet_R", "fan_gearbox",
                    "turret_ring", "turret_shell", "traverse_pump", "traverse_gearbox", "handwheel", "generator",
                    "smoke_fan_inlet", "smoke_fan_outlet")]
    m.append({"part": "aux", "source": "turret_shell", "rep": "turret_shell_ext", "group": "aux"})
    for sd in ("L", "R"):
        def t(src, rep):
            m.append({"part": f"track_{sd}", "source": src, "rep": f"track_{rep}_{sd}", "group": "track"})
        for n in ("sprocket", "idler", "touchdown", "scrape", "grains", "suction"):
            t(n, n)
        for n in ("wheels_front", "wheels_mid", "wheels_rear"):
            t(n, n)
        # isound merges wheel / top / slap / rub by X into the three wheel points ("@x"); the bump stops
        # and dampers have no point of their own in the bank (its scenes have no bumps): the same three
        for n in ["slap", "rub"] + [f"bump_stop{i}" for i in range(1, 9)] + ["ht90_front", "ht90_rear"]:
            t(n, "wheels_@x")
        # "hull" (the plate heard outside) is left out: the station forces below take its place
    return m


def room_shake():
    """A blow moves the whole hull, and its air stays behind: p(r) = -rho a . (r - centre) as long as it is slow,
    and mode by mode -rho a . lever_n w_n^2 / (w_n^2 - w^2 + 2 j zeta w_n w), lever_n = phi_n(r) <(x, y, z), phi_n>.
    The levers of all modes add up to r - centre. The strongest ones are baked, for a turret with closed hatches."""
    from isound import cavity as CV, params as IP, paths as PA, render as IR
    md = CV.modes(verbose=False)
    g, room = md["grid"], PA.Interior({})
    air = np.argwhere(g.mask)
    x = g.centres(air)
    phi = md["phi"][:, md["idx"][tuple(air.T)]].astype(float)
    ear = room.phi_at(IR._crew_positions()[0]["driver"])
    lever = ear[:, None] * (phi @ (x - x.mean(0))) * g.h ** 3
    lever[0] = 0
    keep = np.sort(np.argsort(-np.abs(lever).max(1))[:8])
    return {"rho": IP.RHO, "modes": [{"f": float(md["f"][k]), "zeta": float(room.zeta[k]), "lever_m": lever[k].tolist()} for k in keep]}


def main():
    P, F = _isound()
    prop = yaml.safe_load((PY_ROOT / "tank_propagation_sound" / "params" / "propagation.yaml").read_text(encoding="utf-8"))
    ts = yaml.safe_load((PY_ROOT / "tank_track_sound" / "track_sound" / "params" / "track_sound.yaml").read_text(encoding="utf-8"))
    x_lo = float(F.value("hull_inner", "firewall_front_x"))
    x_hi = float(F.value("interior", "track_force_x_range")[1])
    axles = F.value("running_gear", "wheel_axle_x")
    lis = prop["listener"]
    out = {
        "about": "whole-vehicle mix settings baked by tools/bake_vehicle_mix.py",
        "engine_mounts": {"hp_hz": 8.0, "fn_hz": P("paths", "engine_mount_fn"), "zeta": P("paths", "engine_mount_zeta"),
                          "spacing_m": P("paths", "engine_mount_spacing"), "junction": P("paths", "engine_junction"),
                          "points": [["engine_mount_fw0", 0.5], ["engine_mount_fw1", -0.5],
                                     ["engine_mount_floor0", 0.5], ["engine_mount_floor1", -0.5]]},
        "gearbox_mounts": gearbox_mounts(),
        "engine_support": engine_support(),
        "track_structure": {"stations": [i for i, x in enumerate(axles) if x_lo < x < x_hi],
                            "transmissibility": ts["hull_side_plate"]["transmissibility"]["value"]
                            * 10 ** (P("paths", "hull_path_trim_db") / 20),
                            "station_lowpass_hz": 2000.0, "sprocket_lowpass_hz": 3000.0,
                            "arm_share": P("paths", "arm_normal_share"), "torsion_bar_share": P("paths", "torsion_bar_share"),
                            "sprocket_share": P("paths", "sprocket_share")},
        "hull_shake": room_shake(),
        "engine_block": engine_block(P),
        "emitters": emitters(F, prop),
        "interior": interior_map(),
        "track_y": float(F.value("track", "center_y")),
        "head": {"radius_m": lis["head_radius"]["value"], "alpha_min": lis["alpha_min"]["value"],
                 "theta_min_deg": lis["theta_min_deg"]["value"]},
    }
    f = HERE / "data" / "vehicle_mix.json"
    f.write_text(json.dumps(out), encoding="utf-8", newline="\n")
    print(f"wrote {f.name}: {f.stat().st_size / 1024:.0f} KB, {len(out['emitters'])} emitters, "
          f"{len(out['interior'])} interior routes, track stations {out['track_structure']['stations']}")
    print("engine block rms (Pa/s):", [f"{v:.3g}" for v in out["engine_block"]["rms_pa_per_s"]])


if __name__ == "__main__":
    main()
