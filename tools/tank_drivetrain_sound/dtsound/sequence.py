"""OLVAR shift sequence (design doc 5.3), the forward/reverse change, the
steering clutch and brake commands, and the block loop that drives the
torsional chain.

Gear change (all hydraulic, started by the gear lever):
  LEVER       driver moves the lever (lever start / detent / end clicks)
  VALVE       valve opens after a short delay (valve click, oil hiss)
  RELEASE     main clutch released by oil pressure (engine flares)
  DOG_OUT     old dog sleeve slides out once the torque has gone
  SYNC        central synchro brakes or accelerates the input group
  DOG_IN      new sleeve slides in; engages if the speeds match,
              otherwise it is thrown back from the dog faces (ratchet)
  BITE        main clutch quickly back to the bite point
  ENGAGE      then slowly (orifice) to full pressure -> drivetrain shunt
While the shift oil pressure is on (VALVE..ENGAGE) the small gas feeder
opens the throttle by itself so the engine speed does not drop (D 656/21
p.45, 2026-12-17); the throttle is max(driver, feeder).
Forward/reverse: separate lever, only with the clutch pedal down and the
vehicle stopped; the same synchro/dog steps without the hydraulic clutch.

Every step emits an event (time, name, value) that the sound layer turns
into clicks, clunks and hiss. The step times are estimates (drivetrain.yaml
shift.*).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from .chain import (C_BRL, C_BRR, C_DOGREL, C_DOGREQ, C_MC, C_ST0, C_SYNC, C_THR,
                    NCMD, NREC, R, Chain)
from .gearset import RATIO
from .params import FS, P

BLOCK = int(P("common", "block_size"))
SH = {k: P("shift", k) for k in P.raw["shift"]}
FILL = P("steering", "clutch_fill_time")


@dataclass
class Script:
    """Driver inputs as piecewise-linear functions of time, plus discrete
    requests. Each list holds (time, value) breakpoints."""
    duration: float
    throttle: list = field(default_factory=lambda: [(0, 0.0)])
    pedal: list = field(default_factory=lambda: [(0, 0.0)])      # 1 = clutch pedal fully down
    brake: list = field(default_factory=lambda: [(0, 0.0)])      # 0..1 both sides
    shifts: list = field(default_factory=list)                   # (time, gear) gear -1 = reverse
    steer: list = field(default_factory=list)                    # (time, None | "LB" | "LC" | "RB" | "RC")
    fan_stage: list = field(default_factory=list)                # (time, 1 | 2) cooling fan stage switches (review v4)
    fans: list = field(default_factory=list)                     # (time, 0 | 1) their clutch out / in
    gear0: int = 0
    rpm0: float = 800.0
    lift_in_shift: bool = bool(P("shift", "driver_lifts_in_shift"))   # driver model, not the sequencer

    @staticmethod
    def pw(pts, t):
        if t <= pts[0][0]:
            return pts[0][1]
        for (t0, v0), (t1, v1) in zip(pts, pts[1:]):
            if t <= t1:
                return v0 + (v1 - v0) * (t - t0) / max(t1 - t0, 1e-9)
        return pts[-1][1]


class Olvar:
    def __init__(self, chain: Chain, gear0: int, events: list):
        self.ch = chain
        self.gear = gear0
        self.target = gear0
        self.state = "IDLE"
        self.t_state = 0.0
        self.hyd = 1.0               # hydraulic clutch factor (1 = engaged)
        self.sync = 0.0
        self.dog_req = 0.0
        self.dog_rel = 0.0
        self.ev = events
        self.queue = []
        self.reverse_lever = False
        if gear0 != 0:
            r = RATIO[gear0]
            chain.set_arrangement(gear0)
            st = chain.st
            from .chain import S_DOGON, S_DOGRATIO, S_DOGPHI0, S_TH
            st[S_DOGON] = 1.0
            st[S_DOGRATIO] = r
            st[S_DOGPHI0] = st[S_TH + 2] / r - st[S_TH + 3]

    @property
    def in_shift(self):
        return self.state not in ("IDLE",)

    def request(self, t, gear):
        self.queue.append(gear)

    def _go(self, state, t):
        self.state, self.t_state = state, t

    def update(self, t, dt):
        ch = self.ch
        if self.state == "IDLE":
            self.dog_rel = 0.0
            if self.queue:
                self.target = self.queue.pop(0)
                if self.target == self.gear:
                    return
                self.reverse_lever = (self.target == -1) or (self.gear == -1)
                self.ev.append((t, "reverse_lever_start" if self.reverse_lever else "lever_start", 1.0))
                self._go("LEVER", t)
            return
        el = t - self.t_state
        lever_t = SH["reverse_lever_time"] if self.reverse_lever else SH["lever_time"]
        if self.state == "LEVER":
            if el >= 0.45 * lever_t and not getattr(self, "_detent", False):
                self.ev.append((t, "lever_detent", 1.0))
                self._detent = True
            if el >= lever_t:
                self._detent = False
                self.ev.append((t, "lever_end", 1.5 if self.reverse_lever else 1.0))
                self._go("VALVE", t)
        elif self.state == "VALVE":
            if el >= SH["valve_delay"]:
                self.ev.append((t, "valve_open", 1.0))
                self._go("RELEASE", t)
        elif self.state == "RELEASE":
            self.hyd = max(0.0, 1.0 - el / SH["clutch_release_time"])
            if self.hyd <= 0.0:
                self.ev.append((t, "clutch_released", 1.0))
                self._go("DOG_OUT", t)
        elif self.state == "DOG_OUT":
            if self.gear == 0 or not ch.dog_on():
                if el >= SH["dog_out_time"]:
                    self.dog_rel = 0.0
                    if self.gear != 0:
                        self.ev.append((t, "dog_out", 1.0))
                    if self.target != 0:
                        ch.set_arrangement(self.target)      # the claw rings of the new gear
                    self.gear = 0
                    if self.target == 0:
                        self._go("BITE", t)
                    else:
                        self._go("SYNC", t)
                        self.ev.append((t, "synchro_start", 1.0))
            else:
                self.dog_rel = 1.0
                if el > 0.6:      # dog held by torque: wait (driver lifts the foot)
                    pass
        elif self.state == "SYNC":
            r = RATIO[self.target]
            w_t = r * ch.w(3)
            w2 = ch.w(2)
            tol = 0.4 * P("gearbox", "dog_engage_slip") * abs(r)
            if abs(w2 - w_t) < tol or el > SH["synchro_timeout"]:
                self.sync = 0.0
                self.ev.append((t, "synchro_end", abs(w2 - w_t)))
                self._go("DOG_IN", t)
            else:
                self.sync = -1.0 if w2 > w_t else 1.0
        elif self.state == "DOG_IN":
            if el >= SH["dog_in_time"]:
                self.dog_req = RATIO[self.target]
                if el == 0 or not hasattr(self, "_slide"):
                    self.ev.append((t, "sleeve_slide", 1.0))
                    self._slide = True
                if ch.dog_on():
                    self.gear = self.target
                    self.dog_req = 0.0
                    del self._slide
                    self._go("BITE", t)
                elif el > SH["dog_in_time"] + 1.0:
                    # keeps ratcheting: synchro again
                    del self._slide
                    self.dog_req = 0.0
                    self._go("SYNC", t)
        elif self.state == "BITE":
            if self.reverse_lever:
                self.hyd = 1.0       # pedal controls the clutch
                self.ev.append((t, "valve_close", 1.0))
                self._go("IDLE", t)
                return
            self.hyd = SH["bite_fraction"] * min(1.0, el / SH["clutch_bite_time"])
            if el >= SH["clutch_bite_time"]:
                self.ev.append((t, "clutch_bite", 1.0))
                self._go("ENGAGE", t)
        elif self.state == "ENGAGE":
            b = SH["bite_fraction"]
            x = min(1.0, el / SH["clutch_engage_time"])
            self.hyd = b + (1 - b) * x * x
            if x >= 1.0:
                self.ev.append((t, "valve_close", 1.0))
                self._go("IDLE", t)


class Steer:
    """Steering clutch commands with the hydraulic fill time."""
    IDX = {"RB": 0, "LB": 1, "RC": 2, "LC": 3}

    def __init__(self, events):
        self.frac = np.zeros(4)
        self.cmd = None
        self.ev = events

    def update(self, t, dt, cmd):
        if cmd != self.cmd:
            self.ev.append((t, "steer_valve", 1.0 if cmd else 0.6))
            self.cmd = cmd
        for k, j in self.IDX.items():
            goal = 1.0 if cmd == k else 0.0
            step = dt / FILL
            self.frac[j] += np.clip(goal - self.frac[j], -step * 1.5, step)


def simulate(script: Script, seed=3):
    n_blocks = int(math.ceil(script.duration * FS / BLOCK))
    n = n_blocks * BLOCK
    rec = np.zeros((n, NREC))
    events = []
    ch = Chain(rpm0=script.rpm0, arr=script.gear0 or 1, seed=seed)
    ol = Olvar(ch, script.gear0, events)
    steer = Steer(events)
    shifts = sorted(script.shifts)
    steers = sorted(script.steer, key=lambda x: x[0])
    fans = sorted(script.fan_stage, key=lambda x: x[0])
    clutch = sorted(script.fans, key=lambda x: x[0])
    c_prev = np.zeros(NCMD)
    first = True
    hyd_log = np.zeros(n_blocks)
    gear_log = np.zeros(n_blocks)
    arr_log = np.zeros(n_blocks)
    steer_log = np.zeros((n_blocks, 4))
    feeder_log = np.zeros(n_blocks)
    feeder = 0.0
    dt = BLOCK / FS
    for b in range(n_blocks):
        t = b * dt
        while shifts and shifts[0][0] <= t:
            ol.request(t, shifts.pop(0)[1])
        while fans and fans[0][0] <= t:
            ch.set_fan_stage(fans.pop(0)[1])     # at a block boundary, as tanksnd_drivetrain_set_fan_stage
        while clutch and clutch[0][0] <= t:
            ch.set_fans(clutch.pop(0)[1])
        cmd = None
        for ts, c in steers:
            if ts <= t:
                cmd = c
        ol.update(t, dt)
        steer.update(t, dt, cmd)
        thr = Script.pw(script.throttle, t + dt)
        shifting = ol.state in ("VALVE", "RELEASE", "DOG_OUT", "SYNC", "DOG_IN", "BITE", "ENGAGE") \
            and not ol.reverse_lever
        if shifting and script.lift_in_shift and ol.state != "ENGAGE":
            thr = 0.0                        # the driver lets off; back on while the clutch takes up
        # gas feeder (D 656/21 p.45): opens with the shift oil pressure
        goal = SH["gas_feeder_opening"] if shifting else 0.0
        feeder += np.clip(goal - feeder, -dt / SH["gas_feeder_time"] * SH["gas_feeder_opening"],
                          dt / SH["gas_feeder_time"] * SH["gas_feeder_opening"])
        thr = max(thr, feeder)
        feeder_log[b] = feeder
        pedal = Script.pw(script.pedal, t + dt)
        brake = Script.pw(script.brake, t + dt)
        c = np.zeros(NCMD)
        c[C_THR] = thr
        c[C_MC] = ol.hyd * (1.0 - pedal)
        c[C_ST0:C_ST0 + 4] = steer.frac
        c[C_BRL] = brake
        c[C_BRR] = brake
        c[C_SYNC] = ol.sync
        c[C_DOGREQ] = ol.dog_req
        c[C_DOGREL] = ol.dog_rel
        if first:
            c_prev[:] = c
            first = False
        ch.run(c_prev, c, rec, b * BLOCK, BLOCK)
        c_prev = c
        hyd_log[b] = ol.hyd
        gear_log[b] = ol.gear if ch.dog_on() else 0
        arr_log[b] = ch.arr
        steer_log[b] = steer.frac
    # events from the chain itself (ratchet ticks, engagement)
    for k in np.nonzero(rec[:, R["ratchet"]])[0]:
        events.append((k / FS, "ratchet", rec[k, R["ratchet"]]))
    for k in np.nonzero(rec[:, R["engage"]])[0]:
        events.append((k / FS, "dog_engage", rec[k, R["engage"]]))
    events.sort(key=lambda e: e[0])
    tr = {name: rec[:, i] for name, i in R.items()}
    tr["hyd"] = np.repeat(hyd_log, BLOCK)
    tr["gear"] = np.repeat(gear_log, BLOCK)
    tr["arr"] = np.repeat(arr_log, BLOCK)
    tr["steer_frac"] = np.repeat(steer_log, BLOCK, axis=0)
    tr["gas_feeder"] = np.repeat(feeder_log, BLOCK)
    return tr, events
