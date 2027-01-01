"""Bake the drivetrain sound model's inputs into JSON for the C++ library.

    python3 tools/bake_drivetrain.py      -> data/drivetrain.json

Reads (never writes) <PY_ROOT>/tank_drivetrain_sound/. Besides the
yaml (kept as value / unit / status / source), it stores everything the
Python model derives at import or draws from numpy's random generator, so
the C++ side gets the same numbers: the chain's coefficient vector, gear
ratios, mesh geometry, the per-gear manufacturing errors (MeshTE), the
housing / plate / disc modes and the drive-point gains of every bank.
"""
import json
import math
import sys
from pathlib import Path

import numpy as np
from pyroot import PY_ROOT  # noqa: E402

HERE = Path(__file__).resolve().parents[1]
DT = PY_ROOT / "tank_drivetrain_sound"
sys.path.insert(0, str(DT))

import yaml  # noqa: E402
from dtsound import chain as CH  # noqa: E402
from dtsound import events as EV  # noqa: E402
from dtsound import gears as GR  # noqa: E402
from dtsound import gearset as GS  # noqa: E402
from dtsound import render as RD  # noqa: E402
from dtsound import sequence as SQ  # noqa: E402
from dtsound.params import P  # noqa: E402


def L(x):
    return [float(v) for v in np.asarray(x, float).ravel()]


def te_table(z1, z2, seed, prof_scale=1.0, var=0.0):
    t = GR.MeshTE(z1, z2, seed, prof_scale, var)
    return {"z1": int(z1), "z2": int(z2), "prof": L(t.prof), "ph": L(t.ph), "p1": L(t.p1), "p2": L(t.p2),
            "e": L(t.e), "eph": L(t.eph),
            # 2026-12-17 v2 (1) 案 a: the stiffness-variation force is scaled by
            # gear_noise.stiffness_force_scale in dtsound (MeshTE.te). The C++ TE multiplies
            # |F_t|/k by "var" only, so bake the product.
            "var": float(t.var * GR.STIFF_SCALE), "var_unscaled": float(t.var),
            "stiffness_force_scale": float(GR.STIFF_SCALE)}


def scenarios():
    """The listening scenarios of dtsound/scenarios.py, already shifted by the
    pre-roll (absolute times), so the C++ renderer runs the same scripts."""
    from dtsound import scenarios as SC
    out = {}
    for name, sc in SC.SCENARIOS.items():
        sc = dict(sc)
        pre, note = sc.pop("pre"), sc.pop("note")
        s = SC.shifted(pre, **sc)
        pts = lambda v: [[float(t), float(x)] for t, x in v]
        out[name] = {"pre": pre, "lead": SC.LEAD, "duration": s.duration, "gear0": s.gear0, "rpm0": s.rpm0,
                     "throttle": pts(s.throttle), "pedal": pts(s.pedal), "brake": pts(s.brake),
                     "shifts": [[float(t), int(g)] for t, g in s.shifts],
                     "steer": [[float(t), c if c else "none"] for t, c in s.steer],
                     "lift_in_shift": 1.0 if s.lift_in_shift else 0.0, "note": note}
    return out


def v1_torque():
    """Brake torque of engine sound v1 on its rpm x load grid (v1entry.engine._torque_table),
    so the C++ side can turn the chain's crank torque into v1's load 0..1
    (load_from_torque) without Python. Read only from ../tank_engine_v1."""
    root = DT.parent / "tank_engine_v1"
    if str(root) not in sys.path:
        sys.path.insert(0, str(root))
    from v1entry import engine as V1
    rpms, loads, tq = V1._torque_table()
    return {"_source": "tank_engine_v1/v1entry/engine.py _torque_table (read only)",
            "rpm": L(rpms), "load": L(loads), "nm": [L(r) for r in tq]}


def fan_clutch():
    """The clutch of the cooling fans (tank_aux_sound/auxsound/clutch.py), for tanksnd::FanClutch."""
    C, A = CH.CLUTCH, CH._aux_module()
    return {"j_side": float(C.J_SIDE), "capacity": float(A.P("fan", "clutch_capacity")), "ramp": float(A.P("fan", "clutch_ramp")),
            "k_aero": float(A.K_AERO), "coast_torque": float(A.P("fan", "coast_torque")), "w_full": float(C.W_FULL),
            "ratio_by_stage": [C.drive_ratio(1), C.drive_ratio(2)], "efficiency": float(A.ETA_DRIVE)}


def main():
    raw = yaml.safe_load((DT / "params" / "drivetrain.yaml").read_text(encoding="utf-8"))
    names = [n for n in dir(CH) if n.startswith("K_") and isinstance(getattr(CH, n), int)]
    chain = {
        "params": L(CH.build_params(1)),
        "param_index": {n: getattr(CH, n) for n in names},
        "torque_curve_rpm": L(CH.TQ_RPM), "torque_curve_nm": L(CH.TQ_NM),
        "J2": {str(a): float(GS.input_group_inertia(a) + P("main_clutch", "driven_inertia")) for a in GS.ARR},
    }
    # cooling fan stage switched while running (review v4): Kf for stage 1 and 2; params holds
    # the yaml default stage (aux_load.fan_stage)
    chain["aux_fan_k_by_stage"] = [CH.aux_load_coeffs(fan_stage=1)[0], CH.aux_load_coeffs(fan_stage=2)[0]]
    chain["aux_fan_stage_default"] = int(P("aux_load", "fan_stage"))
    chain["aux_fan_clutch"] = fan_clutch()
    rng = np.random.default_rng(3)
    chain["rng_cyl"] = L(np.concatenate([rng.normal(0, 1, 6), rng.uniform(0, 2 * np.pi, 6)]))
    gearsets = {
        "ratio": {str(g): float(GS.RATIO[g]) for g in range(-4, 9)},
        # per arrangement and pair (gearset.PAIRS): loaded, c_in, c_out, torque, loose_m, loose_r (gearset.PairState)
        "pairs": {str(a): [[float(s.loaded), s.c_in, s.c_out, s.torque, s.loose_m, s.loose_r]
                           for s in GS.pair_table(a)] for a in GS.ARR},
        "steering_planetary": {k: int(GS.ST["planetary"][k]) for k in ("sun", "ring", "planets")},
        "final_drive": {**{k: int(GS.FD["planetary"][k]) for k in ("sun", "ring", "planets")},
                        **{k: int(GS.FD["spur"][k]) for k in ("pinion", "wheel")}},
    }
    shift = {k: float(v) for k, v in SQ.SH.items()}
    shift["steer_fill_time"] = float(SQ.FILL)
    ms = {m.name: m for m in GS.gearbox_meshes() + GS.steering_meshes() + GS.final_meshes("L") + GS.final_meshes("R")}
    meshes = {n: {"z": int(m.z), "other": int(m.other), "r_ref": m.r_ref, "b": m.b, "k": m.k, "fn": m.fn, "kind": m.kind}
              for n, m in ms.items()}

    def mesh_te(name, seed):
        m = ms[name]
        return te_table(m.z, m.other, seed, m.prof_scale, m.var)
    te = {}
    for k, n in enumerate(GS.PAIR_NAMES):
        te[str(110 + k)] = mesh_te(n, 110 + k)
        te[str(210 + k)] = te_table(ms[n].z, ms[n].other, 210 + k, 0.4 * ms[n].prof_scale)       # unloaded: rattle
    for seed, n in ((130, "bevel"), (131, "steer_planet_L"), (132, "steer_planet_R"), (140, "fd_spur_L"),
                    (141, "fd_spur_R"), (142, "fd_planet_L"), (143, "fd_planet_R")):
        te[str(seed)] = mesh_te(n, seed)
    # planets (2026-12-17, gears.planet_mesh_force): planet i has its own mesh
    # (seed + 1000 i), mesh phase, load share and moving transfer window
    planets = {}
    kappa = float(P("gear_noise", "planet_window_kappa"))
    for key, mesh, gs, seed in (("steer_L", "steer_planet_L", GS.ST, 131), ("steer_R", "steer_planet_R", GS.ST, 132),
                                ("fd_L", "fd_planet_L", GS.FD, 142), ("fd_R", "fd_planet_R", GS.FD, 143)):
        n_pl, z_ring = int(gs["planetary"]["planets"]), int(gs["planetary"]["ring"])
        rng = np.random.default_rng(seed)        # as planet_mesh_force (rng=None)
        share = 1.0 + rng.normal(0.0, P("gear_noise", "planet_load_share_sd"), n_pl)
        share *= n_pl / share.sum()
        for i in range(1, n_pl):
            te[str(seed + 1000 * i)] = mesh_te(mesh, seed + 1000 * i)
        planets[key] = {"mesh": mesh, "n": n_pl, "z_ring": z_ring, "seed": seed, "share": L(share),
                        "phase": L(GR.planet_phases(z_ring, n_pl)), "kappa": kappa,
                        "norm": float(n_pl * np.exp(-kappa) * np.i0(kappa)),
                        "te": [str(seed + 1000 * i) for i in range(n_pl)]}
    points_used = {
        "gearbox": [*GS.PAIR_NAMES, "churn", "dog", "synchro", "valve", "fork", "main_clutch"],
        "gearbox_lever": ["lever_base"],
        "steering": ["bevel", "planet_L", "planet_R", "clutch_0", "clutch_1", "clutch_2", "clutch_3", "pump",
                     "brake_mount_L", "brake_mount_R", "valve", "coupling_L", "coupling_R"],
        "brake_L": ["pad"], "brake_R": ["pad"], "main_clutch": ["face", "release"],
        "final_L": ["spur", "planet", "coupling"], "final_R": ["spur", "planet", "coupling"], "hull": ["mount"],
        "side_L": ["flange"], "side_R": ["flange"],
        "linkage": ["lever", "detent", "stop"],
    }
    B = RD.banks()
    banks = {}
    for name, pts in points_used.items():
        bk = B["gearbox" if name == "gearbox_lever" else name]
        banks[name] = {"f": L(bk.f), "rad": L(bk.rad), "eta": L(bk.eta),
                       "points": {p: L(bk.point(p)) for p in pts}}
    out = {
        "_note": "Generated by tools/bake_drivetrain.py from tank_drivetrain_sound (read only). Do not edit; edit the yaml and re-bake.",
        "params": raw, "chain": chain, "gearsets": gearsets, "shift": shift, "meshes": meshes, "te": te,
        "banks": banks,
        "gear_noise": {"bearing_transfer": GR.BT, "zeta": GR.ZETA, "rattle_k": GR.K_RATTLE, "rattle_backlash": GR.BL,
                       "rattle_transfer": float(GR.RATTLE_TRANSFER),
                       "loose_gear_drag": P("gearbox", "loose_gear_drag"), "churn_noise": P("gear_noise", "churn_noise"),
                       "roughness": float(P("friction_noise", "roughness")), "lambda": 0.4e-3,
                       "kv_max": float(GR.KV_MAX), "light_load_floor": float(GR.F_FLOOR),
                       "bearing_boss_factor": float(RD.BOSS), "free_points": list(RD.FREE_POINTS)},
        "planets": planets,
        "events": {k: list(v) for k, v in EV.TABLE.items()},
        "positions": {k: list(v) for k, v in RD.POS.items()},
        "scenarios": scenarios(),
        "v1_torque": v1_torque(),
    }
    p = HERE / "data" / "drivetrain.json"
    p.write_text(json.dumps(out, ensure_ascii=False), encoding="utf-8")
    print("wrote", p, p.stat().st_size // 1024, "kB;", {k: len(v["f"]) for k, v in banks.items()})


if __name__ == "__main__":
    main()
