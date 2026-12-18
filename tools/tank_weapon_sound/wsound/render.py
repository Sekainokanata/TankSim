"""Listening renders (Python only; the game uses the C++ chain and
tank_propagation_sound / Steam Audio for propagation).

Exterior: every event (muzzle blast, precursor, projectile shock) is drawn
per path (direct and ground image) with its own non-linear waveform at that
path length (blast.py hands over to linear propagation at r_h), then per ear:
ISO 9613-1 air absorption (minimum phase), plane-wave ground reflection
(Miki impedance, spherical-wave Q with the ground wave) on the image path, Brown-Duda head shadow and the interaural delay.
Fractional arrival times are exact (events are sampled oversampled at their
own arrival time).

Interior: sources in Pa*m at 1 m, 1/r and delay to each ear (ears +-0.09 m
across the head), plus one diffuse cabin tail (RT 0.2 s, estimate for the
small, hard, crowded fighting compartment).
"""
from __future__ import annotations

import json
import math

import numpy as np
from scipy.io import wavfile
from scipy.signal import butter, fftconvolve, lfilter

from . import blast, loudness, shock
from .dsp import bl_event, delay_frac, ground_q, head_shadow, iso9613_alpha, min_phase
from .params import C_AIR, FS, P, RH, ROOT, TEMP_C

OUT = ROOT / "out"
EAR_HALF = 0.09


def _nfft(n):
    return 1 << int(math.ceil(math.log2(max(n, 256))))


def _ears(listener, look_at):
    L = np.asarray(listener, float)
    f = np.asarray(look_at, float) - L
    f[2] = 0
    f /= max(np.linalg.norm(f), 1e-9)
    left = np.cross([0, 0, 1.0], f)
    return [(L + EAR_HALF * left, left), (L - EAR_HALF * left, -left)]


def _place(out, ch, seg, i0):
    a, b = max(i0, 0), min(i0 + len(seg), len(out))
    if b > a:
        out[a:b, ch] += seg[a - i0:b - i0]


def _path(out, func, t_arr, seg_dur, r_abs, ear_axes, arrive_dir, rp_sin=None, pre=0.004, r_img=None):
    """func(t): pressure waveform at the listener (t = 0 at the front).
    arrive_dir: unit vector of travel at the listener. r_abs: path length for
    air absorption."""
    for ch, (pos_ear, axis) in enumerate(ear_axes):
        # interaural: ear position relative to head centre along the wave
        dt = -float(np.dot(axis * EAR_HALF, arrive_dir)) / C_AIR
        t = t_arr + dt
        i0 = int(math.floor(t * FS - pre * FS))
        frac0 = t - i0 / FS                                 # event starts this far into the segment
        n = int((seg_dur + pre) * FS) + 512
        nf = _nfft(n + 2048)
        seg = bl_event(func, frac0, seg_dur, nf)
        S = np.fft.rfft(seg)
        fr = np.fft.rfftfreq(nf, 1 / FS)
        mag = 10 ** (-iso9613_alpha(fr, TEMP_C, RH) * r_abs / 20)
        H = min_phase(mag, nf)
        cos_s = float(np.dot(axis, -arrive_dir))
        H = H * head_shadow(fr, cos_s)
        if rp_sin is not None:
            H = H * ground_q(fr, rp_sin, r_img, P("common", "ground_sigma"))
        y = np.fft.irfft(S * H, nf)
        _place(out, ch, y, i0)


def _mirror(p):
    q = np.array(p, float)
    q[2] = -q[2]
    return q


def add_blast(out, E, muzzle, bore, listener, look_at, t_shot=0.0, table="blast", precursor=None):
    """Muzzle blast (+ optional precursor energy) at a listener: direct and ground image."""
    ears = _ears(listener, look_at)
    info = {}
    for tag, dest in (("direct", np.asarray(listener, float)), ("ground", _mirror(listener))):
        c, s_el, r = blast.direction_terms(muzzle, bore, dest)
        f, inf = blast.muzzle_event(E, r, c, s_el, table)
        ta = blast.arrival_time(r, inf["E_dir"])
        u = (dest - np.asarray(muzzle)) / r
        if tag == "ground":
            u[2] = -u[2]
            rp = (muzzle[2] + listener[2]) / r
        else:
            rp = None
        r_abs = max(r - inf["r_handoff"], 0.0) if r > inf["r_handoff"] else 0.0
        _path(out, f, t_shot + ta, 8 * inf["T_s"] + 0.04, r_abs, ears, u, rp, r_img=r)
        if precursor:
            fp, ip = blast.muzzle_event(precursor, r, c, s_el, "mg34")
            _path(out, fp, t_shot + ta - P("blast", "precursor_lead") * min(1.0, 10.0 / r),
                  8 * ip["T_s"] + 0.02, r_abs, ears, u, rp, r_img=r)
        info[tag] = {"r_m": round(r, 1), "peak_pa": round(inf["peak_pa"], 1),
                     "dir_db": round(inf["dir_db"], 1), "arrival_s": round(t_shot + ta, 4),
                     "T_ms": round(inf["T_s"] * 1e3, 2)}
    return info


def add_shock(out, tr, d, l, listener, look_at, t_shot=0.0):
    ears = _ears(listener, look_at)
    info = {}
    for tag, dest in (("direct", np.asarray(listener, float)), ("ground", _mirror(listener))):
        a = shock.arrival(tr, dest)
        if a is None:
            info[tag] = None
            continue
        dp, T = shock.whitham(a["M"], a["b"], d, l)
        tau = blast.rise_time(dp)
        f, t0 = shock.n_wave(dp, T, tau)
        u = np.asarray(a["dir"], float)
        rp = None
        if tag == "ground":
            u = u.copy(); u[2] = -u[2]
            rp = abs(u[2])
        _path(out, f, t_shot + a["t_arr"] - t0, T + 6 * tau + 0.02, a["r_ray"], ears, u, rp, r_img=a["r_ray"])
        info[tag] = {"t_arr_s": round(t_shot + a["t_arr"], 4), "M": round(a["M"], 2), "b_m": round(a["b"], 1),
                     "dp_pa": round(dp, 1), "T_ms": round(T * 1e3, 2)}
    return info


# ---------------------------------------------------------------- interior
def cabin_ir(rt=0.2, seed=5):
    rng = np.random.default_rng(seed)
    L = int(rt * 1.6 * FS)
    t = np.arange(L) / FS
    ir = rng.standard_normal((L, 2)) * np.exp(-6.9 * t / rt)[:, None]
    b, a = butter(1, 5000 / (FS / 2))
    ir = lfilter(b, a, ir, axis=0)
    ir[: int(0.002 * FS)] = 0                                # direct sound handled separately
    return ir / np.sqrt((ir ** 2).sum(axis=0)) * 0.6


def interior_mix(src, pos, ear_pos, look_at, rt=0.2, extra=None):
    """src: name -> Pa*m mono; pos: name -> xyz. extra: list of stereo arrays
    already at the ears (e.g. hatch leak)."""
    n = len(next(iter(src.values())))
    out = np.zeros((n, 2))
    ears = _ears(ear_pos, look_at)
    mono = np.zeros(n)
    for k, s in src.items():
        p = np.asarray(pos[k], float)
        for ch, (pe, ax) in enumerate(ears):
            r = max(float(np.linalg.norm(p - pe)), 0.3)
            out[:, ch] += delay_frac(s / r, r / C_AIR * FS, n)     # was int(round(...)) (2026-12-18)
        mono += s / max(float(np.linalg.norm(p - np.asarray(ear_pos))), 0.3)
    ir = cabin_ir(rt)
    for ch in range(2):
        out[:, ch] += fftconvolve(mono, ir[:, ch])[:n]
    if extra is not None:
        for e in extra:
            out[: len(e)] += e[:n]
    return out


def hatch_leak(E, muzzle, bore, hatch, ear, n, a, t_shot=0.0):
    """Blast outside the hatch (free field), through an aperture of radius a."""
    from .armor import hatch_leak_tf
    c, s_el, r = blast.direction_terms(muzzle, bore, hatch)
    f, inf = blast.muzzle_event(E, r, c, s_el)
    ta = blast.arrival_time(r, inf["E_dir"])
    x = bl_event(f, t_shot + ta, 0.05, n)
    d = max(float(np.linalg.norm(np.asarray(hatch) - np.asarray(ear))), 0.3)
    nf = _nfft(n)
    X = np.fft.rfft(x, nf)
    fr = np.fft.rfftfreq(nf, 1 / FS)
    H = hatch_leak_tf(fr, d, a)
    y = np.fft.irfft(X * H, nf)[:n]
    y = delay_frac(y, d / C_AIR * FS, n)                          # was int(round(...)) (2026-12-18)
    return np.stack([y, y * 0.9], axis=1), {"outside_peak_kpa": round(inf["peak_pa"] / 1e3, 1),
                                             "d_m": round(d, 2), "aperture_m": a}


# ---------------------------------------------------------------- writing
def fade(x, t_in=0.002, t_out=0.05):
    a, b = int(t_in * FS), int(t_out * FS)
    x[:a] *= np.linspace(0, 1, a)[:, None]
    x[-b:] *= np.linspace(1, 0, b)[:, None]
    return x


def write_groups(mixes, groups, extra=None):
    """mixes: name -> stereo Pa. groups: group -> [names]. One gain per group,
    loudest file peak at -1 dBFS (as tank_aux_sound)."""
    OUT.mkdir(parents=True, exist_ok=True)
    rep = {"files": {}, "gain_dbfs_per_pa": {}, "note": "peak_pa は物理音圧(左右の大きい方)。out/*.wav は群ごとに共通の倍率で、最大の音が -1 dBFS(物理の比を保つ。実音は耳に危険な大きさなので、再生は小さい音量から)。out/headphone/*.wav は全ファイル共通の表(weapon.yaml の playback)で聴感上の大きさに置き換えたもの。こちらも最初は小さい音量から"}
    for g, names in groups.items():
        peak = max(np.abs(mixes[k]).max() for k in names)
        gain = 10 ** (-1 / 20) / peak
        rep["gain_dbfs_per_pa"][g] = round(20 * math.log10(gain), 2)
        for k in names:
            x = mixes[k]
            wavfile.write(OUT / f"{k}.wav", FS, np.round(np.clip(x * gain, -1, 1) * 32767).astype(np.int16))
            pk = float(np.abs(x).max())
            rep["files"][k] = {"group": g, "dur_s": round(len(x) / FS, 2), "peak_pa": round(pk, 2),
                               "peak_db_spl": round(20 * math.log10(pk / 2e-5), 1),
                               "leq_db_spl": round(float(10 * np.log10((x ** 2).mean() / 4e-10)), 1),
                               "peak_dbfs": round(20 * math.log10(pk * gain), 2)}
            # ヘッドホン用(2026-12-17): 群に関係なく同じ表で、物理の大きさ → 再生の大きさ
            yh, hinfo = loudness.to_playback(x)
            (OUT / "headphone").mkdir(exist_ok=True)
            wavfile.write(OUT / "headphone" / f"{k}.wav", FS, np.round(np.clip(yh, -1, 1) * 32767).astype(np.int16))
            rep["files"][k]["headphone"] = hinfo
    if extra:
        rep.update(extra)
    (OUT / "render_report.json").write_text(json.dumps(rep, ensure_ascii=False, indent=1), encoding="utf-8")
    return rep


# ---------------------------------------------------------------- jet noise path (linear source)
def add_signal(out, sig_pa_m, src, listener, look_at, t0=0.0, gain_fn=None):
    """A linear Pa*m source signal (sampled at FS, time 0 = t0) placed at src:
    1/r, delay, air absorption, ground (spherical-wave Q), head shadow."""
    ears = _ears(listener, look_at)
    tt = np.arange(len(sig_pa_m)) / FS
    for tag, dest in (("direct", np.asarray(listener, float)), ("ground", _mirror(listener))):
        d = dest - np.asarray(src, float)
        r = float(np.linalg.norm(d))
        u = d / r
        g = 1.0 / r
        if gain_fn is not None:
            g *= gain_fn(u)
        rp = None
        if tag == "ground":
            u = u.copy(); u[2] = -u[2]
            rp = (src[2] + listener[2]) / r
        f = (lambda t, g=g: g * np.interp(t, tt, sig_pa_m, left=0.0, right=0.0))
        _path(out, f, t0 + r / C_AIR, len(sig_pa_m) / FS, r, ears, u, rp, r_img=r)


# ---------------------------------------------------------------- listening-only outdoor surroundings
def outdoor_env(dry, r_src, seed=7):
    """Stand-in for the surroundings that Steam Audio adds in the game
    (terrain, tree lines, buildings): a diffuse scattered tail plus a few
    discrete echoes, both from the dry signal itself. For listening only.
    Scattered energy relative to the direct sound grows with distance
    (direct ~1/r^2, scattered ~1/r): ratio = ratio_100m * r / 100 m, capped."""
    from scipy.signal import sosfilt
    n = len(dry)
    rt = P("listening_env", "rt")
    ratio_db = P("listening_env", "tail_ratio_100m_db") + 10 * math.log10(max(r_src, 5.0) / 100.0)
    ratio_db = min(ratio_db, P("listening_env", "tail_ratio_max_db"))
    rng = np.random.default_rng(seed)
    L = int(rt * 1.5 * FS)
    t = np.arange(L) / FS
    ir = rng.standard_normal((L, 2)) * np.exp(-6.9 * t / rt)[:, None]
    # longer paths lose highs: cross-fade from 3 kHz to 400 Hz low-pass over the tail
    s1 = butter(2, 3000 / (FS / 2), output="sos")
    s2 = butter(2, 400 / (FS / 2), output="sos")
    a = sosfilt(s1, ir, axis=0)
    b = sosfilt(s2, ir, axis=0)
    w = np.clip(t / (0.6 * rt), 0, 1)[:, None]
    ir = a * (1 - w) + b * w
    onset = int(P("listening_env", "predelay") * FS)
    ir[:onset] = 0
    ir /= np.sqrt((ir ** 2).sum(axis=0))
    ir *= 10 ** (ratio_db / 20)
    # discrete echoes (tree line / slope), low-passed
    for k, (dly, lvl) in enumerate(P("listening_env", "echoes")):
        i = int(dly * FS)
        if i < L:
            lv = 10 ** ((lvl + 10 * math.log10(max(r_src, 5.0) / 100.0) * 0.5) / 20)
            ir[i, k % 2] += lv
            ir[i + int(0.0007 * FS), (k + 1) % 2] += lv * 0.7
    ir[:, 0] = sosfilt(butter(1, 2500 / (FS / 2), output="sos"), ir[:, 0])
    ir[:, 1] = sosfilt(butter(1, 2500 / (FS / 2), output="sos"), ir[:, 1])
    mono = dry.mean(axis=1)
    m = n + L - 1
    wet = np.stack([fftconvolve(mono, ir[:, 0])[:m], fftconvolve(mono, ir[:, 1])[:m]], axis=1)
    out = np.zeros((m, 2))
    out[:n] += dry
    out += wet
    return out
