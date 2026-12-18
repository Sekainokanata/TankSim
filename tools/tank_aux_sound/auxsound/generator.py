"""Generator (design doc ch. 6): DC generator driven from the engine.

Sound parts, all as forces on a small cylindrical housing (modal bank):
  - armature slot passing (magnetic force ripple): 15 x n and harmonics,
    grows with the load current (here: on after cut-in)
  - commutator: brush over segment steps, 30 x n with random amplitude
  - cooling fan: 11 blades, broadband + blade tone (fan law, small)
  - cut-out relay of the regulator: a click when the generator voltage
    passes the battery voltage (engine about 950 rpm), and again on the way
    down
C++: FGeneratorSound::Process(EngineRadPerSec[], Out[]).
"""
from __future__ import annotations

import math

import numpy as np

from . import dsp
from .modal import Bank
from .params import FS, P, RHO_C


def render(w_engine, seed=31):
    w_engine = np.asarray(w_engine, float)
    n = len(w_engine)
    rng = np.random.default_rng(seed)
    n_g = w_engine * P("generator", "ratio") / (2 * math.pi)          # rev/s
    rpm_e = w_engine * 60 / (2 * math.pi)
    cut = P("generator", "cut_in_engine_rpm")
    # relay with hysteresis (opens 10 % lower)
    on = np.zeros(n, bool)
    state = False
    for i in range(0, n, 64):
        r = rpm_e[i]
        if not state and r > cut:
            state = True
        elif state and r < 0.9 * cut:
            state = False
        on[i:i + 64] = state
    edges = np.nonzero(np.diff(on.astype(int)))[0]
    load = dsp.onepole_lp(on.astype(float), 3.0)                       # current builds up over ~0.1 s
    ph = np.cumsum(n_g) / FS * 2 * np.pi
    slots = P("generator", "slots")
    F_slot = P("generator", "slot_force") * (0.3 + 0.7 * load) * (
        np.cos(slots * ph) + 0.5 * np.cos(2 * slots * ph + 0.7) + 0.25 * np.cos(3 * slots * ph + 2.1))
    t_seg, _ = dsp.crossings(np.cumsum(n_g) / FS * P("generator", "commutator_segments"))
    a_seg = P("generator", "brush_force") * rng.uniform(0.5, 1.5, len(t_seg)) * np.minimum(
        1.0, np.interp(t_seg * FS, np.arange(n), n_g) / 20.0)
    F_brush = dsp.place_pulses(n, t_seg, a_seg, np.full(len(t_seg), 0.06e-3))
    F_brush += 0.3 * P("generator", "brush_force") * np.clip(n_g / 30, 0, 1.5) * dsp.bandpass(rng.standard_normal(n), 2000, 12000)
    t_rel = (edges + 1) / FS
    F_rel = dsp.place_pulses(n, t_rel, np.full(len(t_rel), P("generator", "relay_force")), np.full(len(t_rel), 0.15e-3))
    housing = Bank.box("generator", (0.38, 0.20, 0.20), 0.005, 0.02, seed=32, f_max=12000)
    relay_box = Bank.box("regulator", (0.15, 0.10, 0.08), 0.0015, 0.03, seed=33, f_max=12000)
    p = housing.respond({"slot": F_slot, "brush": F_brush}, n) + relay_box.respond({"relay": F_rel}, n)
    # cooling fan: fan law scaled from the main fans (Lw ~ 50 log(n D^?)), ~ 1/30 of the power
    u_tip = math.pi * P("generator", "fan_diameter") * n_g
    W = 1e-12 * 10 ** ((50 * np.log10(np.maximum(u_tip, 1e-3) / 30.0) + 72) / 10)
    p_rms = np.sqrt(RHO_C * W / (4 * math.pi))
    bb = dsp.bandpass(rng.standard_normal(n), 400, 8000)
    bb *= p_rms / (np.sqrt((bb ** 2).mean()) + 1e-12)
    bpf = P("generator", "fan_blades") * ph
    tone = p_rms * 0.5 * np.cos(bpf + 0.4 * dsp.lowpass_noise(rng, n, 20.0, 1)[0])
    p += bb + tone
    info = {"relay_click_times_s": [float(t) for t in t_rel],
            "gen_rpm_max": float(n_g.max() * 60)}
    return {"generator": p}, info


POSITIONS = {"generator": tuple(P("generator", "position"))}
