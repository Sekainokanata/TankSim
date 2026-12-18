"""Engine load from the auxiliaries (2026-12-18, review v3 of 本拠).

What the engine has to supply to the cooling fans and the generator, as
shaft power (W) and torque at the crankshaft (N·m), for the drivetrain thread
to add to the v1 load (V1.load_from_torque takes the net crank torque).
Depends only on params/auxiliary.yaml (no numba, no sound code), so it can
be imported alone:

    import sys; sys.path.insert(0, "/mnt/project-files/tank_aux_sound")
    from auxsound import load as AL
    P_W = AL.shaft_power(engine_rpm, stage=1)          # scalar or array
    T_Nm = AL.crank_torque(engine_rpm, stage=1)
    parts = AL.shaft_power(engine_rpm, stage=1, parts=True)   # dict

Model (values in params/auxiliary.yaml, fan.* and generator.*):
  fan, per fan:  P = shaft_power_ref * (n_fan / ref_fan_rpm)^3
                 (Q ∝ n, Δp ∝ n², P = Q Δp / η; the same K_AERO as fan.py),
                 n_fan = engine_rpm * ratio_flange[stage-1] * 124/110 * 70/66,
                 4 fans (2 per side clutch), engine side = P / drive_efficiency.
                 A side whose clutch is out (clutch[i] = 0) takes nothing.
                 Steady state only: while a clutch slips (engaging), the
                 engine sees clutch_capacity * w_drive on that side instead;
                 fan.render returns the per-sample slip power for that case.
  generator:     relay closed (engine above cut_in_engine_rpm; opens again
                 below 0.9 x): electrical_power / efficiency;
                 relay open: no_load_power * engine_rpm / 2000.
                 gen_on overrides the relay (True/False or array).
"""
from __future__ import annotations

import math

import numpy as np

from .params import P

N_FANS = int(P("fan", "count"))
I_TAIL = P("fan", "ratio_shaft_to_main") * P("fan", "ratio_main_to_fan")
REF_RPM = P("fan", "ref_fan_rpm")
P_REF = P("fan", "ref_flow") * P("fan", "ref_dp") / P("fan", "efficiency")   # W per fan
assert abs(P_REF - P("fan", "shaft_power_ref")) < 1.0, "fan.shaft_power_ref out of step with ref_flow/ref_dp/efficiency"
ETA_DRIVE = P("fan", "drive_efficiency")


def fan_rpm(engine_rpm, stage=1):
    return np.asarray(engine_rpm, float) * P("fan", "ratio_flange")[stage - 1] * I_TAIL


def generator_on(engine_rpm):
    """Relay state with hysteresis along a time series (or a scalar)."""
    r = np.atleast_1d(np.asarray(engine_rpm, float))
    cut = P("generator", "cut_in_engine_rpm")
    on = np.zeros(r.shape, bool)
    state = bool(r[0] > cut)
    for i, x in enumerate(r):
        if not state and x > cut:
            state = True
        elif state and x < 0.9 * cut:
            state = False
        on[i] = state
    return on if np.ndim(engine_rpm) else bool(on[0])


def shaft_power(engine_rpm, stage=1, clutch=(1.0, 1.0), gen_on=None, parts=False):
    """Power (W) the engine supplies to the auxiliaries, at the crank."""
    rpm = np.asarray(engine_rpm, float)
    nf = fan_rpm(rpm, stage)
    per_fan = P_REF * (np.maximum(nf, 0.0) / REF_RPM) ** 3
    c = [np.asarray(x, float) for x in clutch]
    fan = per_fan * (N_FANS / 2) * (c[0] + c[1]) / ETA_DRIVE
    on = generator_on(rpm) if gen_on is None else np.asarray(gen_on, bool)
    gen = np.where(on, P("generator", "electrical_power") / P("generator", "efficiency"),
                   P("generator", "no_load_power") * np.maximum(rpm, 0.0) / 2000.0)
    if parts:
        return {"fan": fan, "generator": gen, "total": fan + gen}
    return fan + gen


def crank_torque(engine_rpm, stage=1, clutch=(1.0, 1.0), gen_on=None, parts=False):
    """Torque (N·m) at the crank = shaft_power / ω_engine (0 at standstill)."""
    rpm = np.asarray(engine_rpm, float)
    w = rpm * 2 * math.pi / 60
    out = shaft_power(rpm, stage, clutch, gen_on, parts=True)
    t = {k: np.where(w > 1.0, v / np.maximum(w, 1.0), 0.0) for k, v in out.items()}
    return t if parts else t["total"]


if __name__ == "__main__":
    print(f"fan shaft power per fan at {REF_RPM:.0f} fan rpm: {P_REF:.0f} W")
    print("engine rpm | stage | fans kW | generator kW | total kW | torque N·m")
    for st in (1, 2):
        for r in (800, 1000, 1500, 2000, 2500, 3000):
            d = shaft_power(r, st, parts=True)
            T = crank_torque(r, st)
            print(f"{r:10d} | {st:5d} | {float(d['fan'])/1e3:7.2f} | {float(d['generator'])/1e3:12.2f} | "
                  f"{float(d['total'])/1e3:8.2f} | {float(T):9.1f}")
