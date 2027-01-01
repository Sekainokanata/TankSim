"""The clutch of the cooling fans and the run of the two fans of one side (2027-01-01).

One piece of code for the sound (fan.py) and for the load on the engine (../tank_drivetrain_sound
dtsound/chain.py), as tanksnd/fan_clutch.hpp in C++: both get the same speed and the same torque.

HL 230 (D 656/21 p.9, PDF p.13): a centrifugal clutch in the two-speed gear at the engine. It slips
above a certain torque, its weights press as the fans pull, and switched off the whole fan drive
comes to rest. So, all at the fan shaft:
  out           the fans run down against the air and coast_torque (bearings, seals, gears)
  taken along   torque up to clutch_capacity x lever x (speed of the drive / W_FULL)^2
  in            the speed of the drive; slips only above the full clutch_capacity (as before)
"""
from __future__ import annotations

import math

from numba import njit

from .load import I_TAIL, K_AERO, RATIO_FLANGE, REF_RPM
from .params import BLOCK, FS, P

J_SIDE = 2 * P("fan", "inertia") + 0.01                                    # kg m2, two fans and their drive
W_FULL = REF_RPM * 2 * math.pi / 60 * float(RATIO_FLANGE[1] / RATIO_FLANGE[0])   # rad/s, stage 2, engine 3000 rpm
# what step() needs, and its state
PARAMS = (J_SIDE, P("fan", "clutch_capacity"), math.exp(-1.0 / (P("fan", "clutch_ramp") / 3 * FS)), K_AERO,
          P("fan", "coast_torque"), W_FULL)
PRESS, W, BEFORE, LOCKED, TAKEN, SLIP, TORQUE, SETTLE, N_STATE = range(9)
START = (1.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, float(BLOCK))


@njit(cache=True)
def step(s, q, wd, on):
    """One sample. s: state (START), q: PARAMS, wd: speed of the drive, on: 0 out .. 1 in."""
    j, capacity, a, k_aero, drag, w_full = q
    dt = 1.0 / 48000.0
    out = not on > 0.5
    if s[SETTLE] > 0:                            # the first block: in and up to speed, or at rest
        s[SETTLE] -= 1
        s[PRESS] = on
        s[W] = 0.0 if out else wd
        s[LOCKED] = s[TAKEN] = 0.0 if out else 1.0
        s[BEFORE] = wd
    s[PRESS] = (1 - a) * on + a * s[PRESS]
    if out:
        s[TAKEN] = 0.0
    most = capacity * s[PRESS]
    if s[TAKEN] < 0.5:
        most *= (wd / w_full) * (wd / w_full)    # the weights
    w = s[W]
    air = 2.0 * k_aero * w * abs(w)
    s[SLIP] = 0.0
    if s[LOCKED] > 0.5:
        need = j * (wd - s[BEFORE]) / dt + 2.0 * k_aero * wd * abs(wd)
        if abs(need) <= most:
            s[BEFORE] = s[W] = wd
            s[TORQUE] = 2.0 * k_aero * wd * abs(wd)
            s[TAKEN] = 0.0 if out else 1.0
            return
        s[LOCKED] = 0.0
    torque = most if wd >= w else -most
    nxt = w + dt * (torque - air) / j
    if out or (s[TAKEN] < 0.5 and most < drag):  # while the clutch carries, these losses are in drive_efficiency
        less = dt * drag / j
        nxt = 0.0 if abs(nxt) <= less else nxt - math.copysign(less, nxt)
        if nxt == 0.0 and w == 0.0:
            torque = 0.0                         # they stand
    if wd != w and (wd - w) * (wd - nxt) <= 0.0 and most > 0.0:
        nxt = wd
        s[LOCKED] = 1.0
    s[SLIP] = abs(torque * (wd - w))
    s[TORQUE] = torque
    s[W] = nxt
    s[BEFORE] = wd


def drive_ratio(stage):
    """Speed of the fans over that of the crank, stage 1 or 2."""
    return float(RATIO_FLANGE[stage - 1]) * I_TAIL
