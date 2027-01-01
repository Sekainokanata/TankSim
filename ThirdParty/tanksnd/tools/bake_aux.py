"""Bake the auxiliary sound model's inputs into JSON for the C++ library.

    python3 tools/bake_aux.py      -> data/auxiliary.json

Reads (never writes) <PY_ROOT>/tank_aux_sound/. Stores the yaml
(value / unit / status / source), the 29 third-octave band filters and their
unit powers (dsp.BAND_SOS, dsp.BAND_UNIT), the packed traverse mechanics
parameters (turret.pack()), every modal bank with the drive-point gains the
Python model draws from numpy (so C++ radiates through the same modes), and
the listening scenes of scenarios.py as compact breakpoints. The scene
description is checked here against scenarios.scene_list() sample by sample.
"""
import json
import math
import sys
from pathlib import Path

import numpy as np
from pyroot import PY_ROOT  # noqa: E402

HERE = Path(__file__).resolve().parents[1]
AX = PY_ROOT / "tank_aux_sound"
sys.path.insert(0, str(AX))

import yaml  # noqa: E402
from auxsound import dsp, fan, generator, smoke_fan, turret  # noqa: E402
from auxsound.modal import Bank  # noqa: E402
from auxsound.params import FS, RHO_C, _num  # noqa: E402
import scenarios as SCN  # noqa: E402


def L(x):
    return [float(v) for v in np.asarray(x, float).ravel()]


def bank_json(b: Bank, keys, group_gain=None):
    for k in keys:
        b.point(k, group_gain.get(k) if group_gain else None)
    return {"name": b.name, "f": L(b.f), "eta": L(b.eta), "rad": L(b.rad),
            "group": [int(g) for g in np.asarray(b.group).ravel()],
            "points": {k: L(b.points[k]) for k in keys}}


def _has_ref(v):
    if isinstance(v, str):
        return v.startswith("@")
    if isinstance(v, list):
        return any(_has_ref(x) for x in v)
    return False


def resolve_refs(node):
    """2026-12-17 (T6): the yaml writes positions as "@group.key" references to
    tank_common/vehicle_frame.yaml. Resolve them here (same rule as
    auxsound.params._num), keep the reference text in "value_ref"."""
    if isinstance(node, dict):
        out = {}
        for k, v in node.items():
            if k == "value" and _has_ref(v):
                out["value"] = _num(v)
                out["value_ref"] = v
            else:
                out[k] = resolve_refs(v)
        return out
    if isinstance(node, list):
        return [resolve_refs(v) for v in node]
    return node


# Scene breakpoints (mirror of scenarios.scene_list(); verified below).
#   rpm: [[t...], [v...]] for np.interp
#   pedal: [[t0, t1, value, lo_inclusive], ...]  (value where t0 <(=) t < t1)
#   clutch_off: [t0, t1] -> 0 where t0 < t < t1 (both sides), else 1
#   hand_rpm: [[t...], [v...]]  handwheel speed, angle = cumsum(rpm/60*2pi)/FS
SCENES = {}
for st in (1, 2):
    for tag, rpm in (("idle", 800.0), ("high", 2500.0)):
        SCENES[f"fan_stage{st}_{tag}"] = {"kind": "fan", "dur": 6.0, "rpm": [[0.0], [rpm]], "stage": st}
SCENES["fan_stage1_sweep"] = {"kind": "fan", "dur": 12.0, "rpm": [[0, 1, 6, 8, 12], [800, 800, 2600, 2600, 800]], "stage": 1}
# 2026-12-18 (review v4): stage switched while running. stage_switch = [[t, stage], ...];
# tanksnd_render applies each at the first block that starts at or after t (as UE calls
# tanksnd_aux_set_fan_stage between blocks), Python at sample round(t * FS).
SCENES["fan_stage_switch_2000rpm"] = {"kind": "fan", "dur": 12.0, "rpm": [[0.0], [2000.0]], "stage": 1,
                                      "stage_switch": [[3.0, 2], [8.0, 1]]}
SCENES["fan_clutch_off_on"] = {"kind": "fan", "dur": 10.0, "rpm": [[0.0], [2000.0]], "stage": 1, "clutch_off": [2.0, 6.0]}
SCENES["traverse_hyd_2000rpm"] = {"kind": "turret", "dur": 16.0, "rpm": [[0.0], [2000.0]], "manual": 0,
                                  "pedal": [[1.0, 5.0, 1.0, 1], [7.0, 9.0, 0.3, 1], [10.5, 12.5, -1.0, 1], [12.5, 13.3, 1.0, 1]]}
SCENES["traverse_hyd_idle"] = {"kind": "turret", "dur": 10.0, "rpm": [[0.0], [800.0]], "manual": 0,
                               "pedal": [[1.0, 7.0, 1.0, 1]]}
SCENES["traverse_manual"] = {"kind": "turret", "dur": 14.0, "rpm": [[0.0], [0.0]], "manual": 1, "pedal": [],
                             "hand_rpm": [[0, 1.0, 1.5, 6.0, 6.5, 10.5, 11.0, 14], [0, 0, 60, 60, 100, 100, 0, 0]],
                             "events": [[0.5, "release"], [12.0, "snap"]]}
SCENES["generator_sweep"] = {"kind": "gen", "dur": 10.0, "rpm": [[0, 1, 4, 6, 9, 10], [800, 800, 2200, 2200, 800, 800]]}
# 2026-12-18 (review v3): turret smoke extractor, engine stopped, switch on 1.0 <= t < 7.0
SCENES["smoke_fan_on_off"] = {"kind": "smoke", "dur": 12.0, "rpm": [[0.0], [0.0]], "switch_on": [1.0, 7.0]}
SCENES["all_aux_idle"] = {"kind": "all", "dur": 8.0, "rpm": [[0.0], [800.0]], "manual": 0, "stage": 1,
                          "pedal": [[3.0, 6.0, 1.0, 0]]}
PEDAL_TAU = 0.05   # scenarios.run_scene: smooth(pedal, 0.05)


def build_inputs(sc):
    t = np.arange(int(sc["dur"] * FS)) / FS
    xs, ys = sc["rpm"]
    rpm = np.full(len(t), float(ys[0])) if len(xs) == 1 else np.interp(t, xs, ys)
    ped = np.zeros(len(t))
    for a, b, v, inc in sc.get("pedal", []):
        m = ((t >= a) if inc else (t > a)) & (t < b)
        ped[m] = v
    hand = None
    if "hand_rpm" in sc:
        hw = np.interp(t, *sc["hand_rpm"])
        hand = np.cumsum(hw / 60 * 2 * math.pi) / FS
    clutch = None
    if "clutch_off" in sc:
        a, b = sc["clutch_off"]
        clutch = np.where((t > a) & (t < b), 0.0, 1.0)
    return t, rpm, ped, hand, clutch


def build_switch(sc):
    """Smoke fan switch 0/1 (scenarios: (t >= a) & (t < b)), or None."""
    if "switch_on" not in sc:
        return None
    t = np.arange(int(sc["dur"] * FS)) / FS
    a, b = sc["switch_on"]
    return ((t >= a) & (t < b)).astype(float)


def smoke_fan_derived():
    """Rotor constants of smoke_fan._rotor (same formulas, J from its bisection) and the
    resolved position (turret u, v, w and the turret axis), so C++ needs no json of the
    weapon thread."""
    SF = smoke_fan
    w0 = 2 * math.pi * SF.N0
    P_sh = SF.Q0 * SF.DP0 / SF.P("smoke_fan", "efficiency")
    T0 = P_sh / w0
    _, info = SF._rotor(np.zeros(2))
    (u, v, w), where = SF.turret_uvw()
    return {"J": float(info["J_kgm2"]), "K": float(0.9 * T0 / w0 ** 2), "b": float(0.1 * T0 / w0),
            "w_nl": float(1.25 * w0), "Tm": float(T0 / (1 - w0 / (1.25 * w0))), "n0": float(SF.N0),
            "a_ann": float(SF.A_ANN), "turret_uvw": [float(u), float(v), float(w)], "position_from": where,
            "axis_x": float(SF.common("turret.axis_x")), "axis_y": float(SF.common("turret.axis_y")),
            "t_spin_up_63_s": float(info["t_spin_up_63_s"]), "t_coast_half_s": float(info["t_coast_half_s"])}


def verify():
    S = SCN.scene_list()
    assert set(S) == set(SCENES), (set(S) ^ set(SCENES))
    for name, (kind, a, _) in S.items():
        sc = SCENES[name]
        assert sc["kind"] == kind, name
        t, rpm, ped, hand, clutch = build_inputs(sc)
        assert np.array_equal(rpm, np.asarray(a["rpm"], float)), name
        if "pedal" in a:
            assert np.array_equal(ped, a["pedal"]), name
        if "hand" in a:
            assert np.array_equal(hand, a["hand"]), name
        if "clutch" in a:
            assert np.array_equal(clutch, a["clutch"][0]) and np.array_equal(clutch, a["clutch"][1]), name
        if "stage" in a:
            if isinstance(a["stage"], (list, tuple)):     # switch events [(t, stage), ...]
                assert [[float(t), int(v)] for t, v in a["stage"]] == sc["stage_switch"], name
            else:
                assert a["stage"] == sc["stage"], name
        if "switch" in a:
            assert np.array_equal(build_switch(sc), np.asarray(a["switch"], float)), name
        if "manual" in a:
            assert a["manual"] == sc["manual"], name
        assert [list(e) for e in a.get("events", [])] == sc.get("events", []), name


def main():
    verify()
    # params/auxiliary.yaml (was aux.yaml: "aux" is a reserved device name on Windows)
    raw = resolve_refs(yaml.safe_load((AX / "params" / "auxiliary.yaml").read_text(encoding="utf-8")))
    B = turret.banks()
    gp_ring = {0: 1.0, 1: 0.25, 2: 0.25, 3: 0.25, 4: 0.10}
    banks = {
        "fan_gearbox": bank_json(Bank.box("fan_gearbox", (0.30, 0.22, 0.20), 0.008, 0.02, seed=31, f_max=8000),
                                 ["mesh1", "mesh2"]),
        "generator": bank_json(Bank.box("generator", (0.38, 0.20, 0.20), 0.005, 0.02, seed=32, f_max=12000),
                               ["slot", "brush"]),
        "regulator": bank_json(Bank.box("regulator", (0.15, 0.10, 0.08), 0.0015, 0.03, seed=33, f_max=12000),
                               ["relay"]),
        "turret": bank_json(B["turret"], ["pinion", "race_a", "race_b", "race_c"],
                            {k: gp_ring for k in ("pinion", "race_a", "race_b", "race_c")}),
        "pump": bank_json(B["pump"], ["cam", "relief", "motor"]),
        "floor": bank_json(B["floor"], ["mount"]),
        "traverse_gearbox": bank_json(B["gearbox"], ["spur", "worm", "chain"]),
        "hand": bank_json(B["hand"], ["chain", "detent"]),
        # 2026-12-18: smoke extractor (smoke_fan.render builds the same boxes, same seeds)
        "smoke_fan_housing": bank_json(Bank.box("smoke_fan_housing", tuple(smoke_fan.P("smoke_fan", "housing")),
                                                smoke_fan.P("smoke_fan", "housing_thickness"), 0.02, seed=42,
                                                f_max=12000), ["brush", "ripple"]),
        "smoke_fan_switch": bank_json(Bank.box("smoke_fan_switch", (0.08, 0.06, 0.04), 0.0015, 0.03, seed=43,
                                               f_max=12000), ["switch"]),
    }
    names = ["J_t", "J_w", "k_c", "c_c", "b", "ripple", "T_t", "T_wc", "c_wv", "tan_g", "mu_hi", "mu_lo", "v_mu",
             "r_w", "e_max", "tau_e", "e_rate", "Vp", "Vm", "beta2V", "C_leak", "p_set", "K_rv", "eta_m",
             "k_arm", "T_arm", "c_arm", "i_wr", "i_sp", "i_hw", "ring"]
    pk = turret.pack()
    assert len(pk) == len(names)
    out = {
        "_note": "Generated by tools/bake_aux.py from tank_aux_sound (read only). Do not edit; edit the yaml and re-bake.",
        "params": raw,
        "rho_c": float(RHO_C),
        "bands": {"fc": L(dsp.THIRD_OCT), "unit": L(dsp.BAND_UNIT),
                  "sos": [[L(row) for row in s] for s in dsp.BAND_SOS]},
        "fan": {"k_aero": float(fan.K_AERO), "a_ann": float(fan.A_ANN), "i_tail": float(fan.I_TAIL),
                "n_ref": float(fan.N_REF), "j_side": float(fan.clutch.J_SIDE), "w_full": float(fan.clutch.W_FULL)},
        "smoke_fan": smoke_fan_derived(),
        "turret_pack": {k: float(v) for k, v in zip(names, pk)},
        "turret_derived": {k: float(v) for k, v in turret.derived().items()},
        "banks": banks,
        "scenes": SCENES,
        "pedal_tau": PEDAL_TAU,
    }
    p = HERE / "data" / "auxiliary.json"
    p.write_text(json.dumps(out, ensure_ascii=False), encoding="utf-8")
    print("wrote", p, p.stat().st_size, "bytes;", {k: len(v["f"]) for k, v in banks.items()})


if __name__ == "__main__":
    main()
