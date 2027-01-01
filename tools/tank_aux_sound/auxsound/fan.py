"""Cooling fans (design doc ch. 6): 4 axial fans, 8 blades, driven from the
engine through a 2-speed box (1:1 or 1:1.5 at the flange, then 124/110 and
70/66), one slip clutch per side (2 fans).

Per block (C++ UCoolingFanComponent::ProcessBlock):
  inputs : EngineOmega (rad/s, per sample or ramped), Stage (1/2, chosen
           with the engine stopped), ClutchCmd[2] (0/1, left/right; clutch.py)
  state  : fan speed per side, fan phase per fan, clutch engagement,
           noise-bank filter states
  outputs: 4 outlet sources (round grille over each fan), 2 inlet sources
           (radiator + intake grille, one per side), fan gearbox, clutch.

Sound = blade-passing tones (unsteady blade load from the non-uniform inflow
behind the radiator, Lowson's on-axis form) + broadband from the fan law
(Lw = Lws + 10 log Q + 20 log dp, i.e. ~50 log n) shaped over 1/3 octaves,
+ grille self-noise (dipole, V^6) + radiator insertion loss on the inlet path.
"""
from __future__ import annotations

import math

import numpy as np
from numba import njit
from scipy.signal import lfilter

from . import clutch, dsp
from .load import K_AERO, flange_ratio, stage_series
from .modal import Bank
from .params import BLOCK, C_AIR, FS, P, RHO_C

B = int(P("fan", "blades"))
D = P("fan", "diameter")
A_ANN = math.pi / 4 * D * D * (1 - P("fan", "hub_ratio") ** 2)
I_TAIL = P("fan", "ratio_shaft_to_main") * P("fan", "ratio_main_to_fan")
N_REF = P("fan", "ref_fan_rpm") / 60.0
Q_REF, DP_REF = P("fan", "ref_flow"), P("fan", "ref_dp")
SIGMA = np.array(P("fan", "distortion"))
POS_OUT = [tuple(p) for p in P("fan", "positions")]
POS_IN = [tuple(p) for p in P("fan", "intake_positions")]
POS_GB = tuple(P("fan", "gearbox_position"))


def fan_ratio(stage):
    """Engine -> fan ratio; stage int or per-sample array (load.stage_series)."""
    return flange_ratio(stage) * I_TAIL


@njit(cache=True)
def _side(w_drive, cmd, q, s):
    """One side (2 fans) behind the clutch. Returns fan speed, slip power, torque
    of the clutch and whether it has taken the fans along, per sample."""
    n = len(w_drive)
    out = np.zeros((4, n))
    for i in range(n):
        clutch.step(s, q, w_drive[i], cmd[i])
        out[0, i], out[1, i], out[2, i], out[3, i] = s[clutch.W], s[clutch.SLIP], s[clutch.TORQUE], s[clutch.TAKEN]
    return out


def _block_mean(x):
    nb = int(math.ceil(len(x) / BLOCK))
    pad = np.pad(x, (0, nb * BLOCK - len(x)), mode="edge")
    return pad.reshape(nb, BLOCK).mean(axis=1)


def render(w_engine, stage=None, clutch_cmd=(None, None), seed=11):
    """w_engine: engine speed (rad/s) per sample. stage: cooling fan stage,
    None (= fan.stage_default, 1), 1 / 2, one value per sample, or a list of
    (time_s, stage) switch events (review v4, 2026-12-18: switchable while
    running; UE passes it per block). A switch steps the drive ratio at the
    flange; each side's slip clutch then carries the fans to the new speed
    (slip noise while it slips), as in C++ CoolingFans. clutch_cmd: per side
    an array (0 out / 1 in) per sample or None (= in); out, the fans and their
    gears run down (clutch.py). Returns (sources, info)."""
    n = len(w_engine)
    rng = np.random.default_rng(seed)
    st = stage_series(stage, n)
    i_fan = fan_ratio(st)
    w_drive = np.asarray(w_engine, float) * i_fan
    side_w, side_slip, side_torque, taken = [], [], [], np.zeros(n, bool)
    for s in range(2):
        cmd = np.ones(n) if clutch_cmd[s] is None else np.asarray(clutch_cmd[s], float)
        w, sp, tq, tk = _side(w_drive, cmd, clutch.PARAMS, np.array(clutch.START))
        side_w.append(w)
        side_slip.append(sp)
        side_torque.append(np.abs(tq))
        taken |= tk > 0.5

    const = bool(np.all(st == st[0]))
    src, info = {}, {"fan_ratio": float(i_fan[0]) if const else [float(x) for x in np.unique(i_fan)],
                     "fan_stage": int(st[0]) if const else
                     [(round(float(i) / FS, 4), int(st[i])) for i in np.r_[0, np.flatnonzero(np.diff(st)) + 1]]}
    sh_out = dsp.band_db_shelf(0.3, P("fan", "grille_il_hf"))
    sh_in = dsp.band_db_shelf(P("fan", "radiator_il_lf"), P("fan", "radiator_il_hf"))
    turb = np.where((dsp.THIRD_OCT > 100) & (dsp.THIRD_OCT < 1000),
                    10 ** (P("fan", "radiator_turb_db") / 10), 1.0)
    split = P("fan", "split_outlet")
    inlet = [np.zeros(n), np.zeros(n)]
    jit_d, jit_p = P("fan", "tone_jitter_depth"), P("fan", "tone_phase_jitter")
    korders = np.arange(1, len(SIGMA) + 1)
    for f in range(4):
        side = 0 if f < 2 else 1
        w = side_w[side]
        nrev = np.abs(w) / (2 * math.pi)
        phase = np.cumsum(w) / FS + rng.uniform(0, 2 * math.pi)    # fan shaft angle
        # --- broadband (block rate)
        nb_ = _block_mean(nrev)
        r = nb_ / N_REF
        Q = Q_REF * r
        dp = DP_REF * r * r
        with np.errstate(divide="ignore"):
            Lw = P("fan", "Lws") + 10 * np.log10(np.maximum(Q, 1e-9)) + 20 * np.log10(np.maximum(dp, 1e-9))
        Wac = np.where(r > 1e-3, 10 ** (Lw / 10) * 1e-12, 0.0)
        bpf_b = B * nb_
        bands = dsp.log_parabola_bands(Wac, P("fan", "broadband_peak_ratio") * bpf_b,
                                       P("fan", "broadband_curvature"))
        p2_half = RHO_C / (2 * math.pi)                                # W -> p^2 at 1 m, half space
        # grille self noise (dipole): W = 10^(Lw/10) 1e-12, Lw = 10 log A + 60 log V + K
        Vg = Q / P("fan", "grille_open_area")
        Lg = 10 * math.log10(P("fan", "grille_open_area")) + 60 * np.log10(np.maximum(Vg, 1e-6)) + P("fan", "grille_K")
        Wg = np.where(Vg > 0.05, 10 ** (Lg / 10) * 1e-12, 0.0)
        gb = dsp.log_parabola_bands(Wg, 0.2 * Vg / P("fan", "grille_bar"), 3.0)
        # the same fan noise leaves both ways: one noise (same seed), two band
        # weightings (C++: one noise, two gain sets on the same filters)
        out_bb = dsp.BandNoiseBank(seed * 100 + 50 + f).render(gb * p2_half, n)
        # --- tones (per sample amplitude from the thrust)
        rs = nrev / N_REF
        T = DP_REF * rs * rs * A_ANN
        Om = 2 * math.pi * nrev
        jit = dsp.lowpass_noise(rng, n, 8.0, 2 * len(SIGMA))
        amps = [k * B * Om * T * SIGMA[k - 1] / (4 * math.pi * C_AIR) * (1 + jit_d * jit[k - 1]) for k in korders]
        phs = [jit_p * jit[len(SIGMA) + k - 1] for k in korders]
        fk = [k * B * nrev for k in korders]
        tone_out = sum(amps[i] * math.sqrt(split) * dsp.db_at(fk[i], 0.3, P("fan", "grille_il_hf"))
                       * np.cos(korders[i] * B * phase + phs[i]) for i in range(len(SIGMA)))
        tone_in = sum(amps[i] * math.sqrt(1 - split) * dsp.db_at(fk[i], P("fan", "radiator_il_lf"), P("fan", "radiator_il_hf"))
                      * np.cos(korders[i] * B * phase + phs[i] + 1.3) for i in range(len(SIGMA)))
        # path weighting of the broadband: re-render with weighted band powers
        bb_out = dsp.BandNoiseBank(seed * 100 + f).render(bands * p2_half * split * sh_out[:, None], n)
        bb_in = dsp.BandNoiseBank(seed * 100 + f).render(bands * p2_half * (1 - split) * (sh_in * turb)[:, None], n)
        src[f"fan{f + 1}_outlet"] = tone_out + bb_out + out_bb
        inlet[side] += tone_in + bb_in
        info[f"fan{f + 1}_Lw_db_max"] = float(np.max(np.where(Wac > 0, 10 * np.log10(Wac / 1e-12), 0)))
    src["fan_inlet_L"], src["fan_inlet_R"] = inlet
    # --- clutch slip noise (both clutches sit at the fan drive box)
    slip = side_slip[0] + side_slip[1]
    # acoustic power = eta_ac x slip power, radiated as a monopole at 1 m
    p_cl = np.sqrt(RHO_C * P("fan", "clutch_noise") * slip / (4 * math.pi))
    cn = dsp.bandpass(rng.standard_normal(n), 250, 3500) * p_cl
    # --- fan drive gearbox: two bevel meshes, TE x mesh stiffness -> housing
    gb_bank = Bank.box("fan_gearbox", (0.30, 0.22, 0.20), 0.008, 0.02, seed=31, f_max=8000)
    zs = P("fan", "gear_teeth_shaft")
    zf = P("fan", "gear_teeth_fan")
    w_mean = 0.5 * (side_w[0] + side_w[1])
    # out of the clutch the gears run down with the fans: as if an engine of this speed drove them
    last = np.maximum.accumulate(np.where(taken, np.arange(n), 0))
    flange = np.broadcast_to(flange_ratio(st), n)[last]
    w_gear = np.where(taken, np.asarray(w_engine, float), w_mean / (I_TAIL * flange))
    ph_sh = np.cumsum(w_gear * flange) / FS / (2 * math.pi)        # turns
    ph_main = ph_sh * P("fan", "ratio_shaft_to_main")
    # dynamic mesh force: ~10 % of the static tooth load (dynamic factor of a
    # well-made bevel pair) + a floor from the unloaded transmission error
    r_pitch = 0.05                                     # m, estimated bevel pitch radius
    # N m at the fan shaft, per side: what the fans take; while the clutch slips or is out,
    # what it passes on (eased over 5 ms)
    t_side = 2 * K_AERO * w_mean ** 2
    a = math.exp(-1.0 / (0.005 * FS))
    t_side = t_side + lfilter([1 - a], [1, -a], np.where(taken, 0.0, 0.5 * (side_torque[0] + side_torque[1]) - t_side))
    F_stat = 2 * t_side / r_pitch                      # both sides pass the box
    F_dyn = P("fan", "gear_dyn_fraction") * F_stat + P("fan", "gear_stiffness") * P("fan", "gear_te") * 1e-6 * 0.05
    pe = rng.uniform(0, 6.28, 4)
    F1 = F_dyn * (np.cos(zs[0] * 2 * math.pi * ph_sh + pe[0]) + 0.35 * np.cos(2 * zs[0] * 2 * math.pi * ph_sh + pe[1]))
    F2 = F_dyn * (np.cos(zf[0] * 2 * math.pi * ph_main + pe[2]) + 0.35 * np.cos(2 * zf[0] * 2 * math.pi * ph_main + pe[3]))
    run = np.clip(np.abs(w_gear) / 50.0, 0, 1)
    src["fan_gearbox"] = gb_bank.respond({"mesh1": F1 * run, "mesh2": F2 * run}, n) + cn
    info["fan_speed_rpm_side"] = [float(x.max() * 60 / 2 / math.pi) for x in side_w]
    info["_side_w"] = side_w
    info["_slip"] = side_slip
    return src, info


POSITIONS = {**{f"fan{i + 1}_outlet": POS_OUT[i] for i in range(4)},
             "fan_inlet_L": POS_IN[0], "fan_inlet_R": POS_IN[1], "fan_gearbox": POS_GB}
