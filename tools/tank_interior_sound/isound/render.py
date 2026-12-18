"""Listening renders at the five crew positions.

  python3 -m isound.render            all scenes
  python3 -m isound.render idle drive one scene each
  python3 -m isound.render drive --crew driver   the player's crew position only (2026-12-18)
  ISOUND_WORKERS=4  threads (one per crew position)

Output: out/<scene>__<crew>[__variant].wav (stereo, 48 kHz, 24-bit) and
out/render_report.json. All files share one scale: full scale = FULL_SCALE_PA,
so loudness compares across files as heard in the tank (no normalising).
"""
from __future__ import annotations

import json
import math
import os
import sys
import time

import numpy as np
from scipy.io import wavfile
from scipy.signal import butter, sosfilt

from . import paths as PA
from . import sources as S
from .params import FS, OUT, P, PROJ

sys.dont_write_bytecode = True
FULL_SCALE_PA = 400.0       # Pa = 146 dB, kept from 2026-12-16 so files compare; the peaks are in render_report.json (peak_Pa)
CREW = ["commander", "gunner", "loader", "driver", "radio_operator"]
CREW_JA = {"commander": "車長", "gunner": "砲手", "loader": "装填手", "driver": "操縦手", "radio_operator": "無線手"}
OPEN_MARCH = {"commander_hatch": 1.0, "loader_hatch": 1.0, "driver_hatch": 1.0, "radio_hatch": 1.0}
RPM = 2 * math.pi / 60
WEAPON_FULL_SCALE_PA = 20000.0   # Pa = 180 dB for the gun / mg files only (the blast would clip at 400 Pa)
WEAPON_NOTE = {"gun": "主砲 Pzgr. 39 の 1 発(t = 0 発射、閉鎖機が開く・薬莢が落ちる・次弾の装填まで 6 s)。砲塔 0°・俯仰 0°。"
                      "武装スレッドの interior_sources.json。装填手のハッチは大きさのある開口(縁の回折込み)",
               "mg": "同軸 MG と車体 MG の 15 発の連射(武装スレッドの interior_sources.json)。ハッチ閉"}


# ------------------------------------------------------------------ scenes
def _scripts():
    from dtsound import scenarios as DS
    sc = {}
    a = dict(DS.SCENARIOS["05_idle_neutral"])
    sc["idle"] = dict(dt=a, pedal_turret=None,
                      note="中立でアイドリング(約 800 rpm)。4 s で操縦手がクラッチペダルを踏む(変速機の遊び歯車の打音が止まる)")
    a = dict(DS.SCENARIOS["02_shift_1-2-3"])
    sc["shift"] = dict(dt=a, pedal_turret=None,
                       note="1 速で走り出したところ → 3 s で 2 速、9 s で 3 速(油圧変速、アクセルは踏んだまま)。地面は土")
    pre = 24.0
    sc["drive"] = dict(dt=dict(
        pre=pre, duration=12.0,
        throttle=DS._pre(DS.LAUNCH_T, [(0, 0.8)], pre),
        pedal=DS._pre(DS.LAUNCH_P, [(0, 0)], pre),
        shifts=[(-pre + 0.4, 1), (-17.0, 2), (-11.0, 3), (-5.0, 4)], gear0=0, note=""),
        pedal_turret=None,
        note="4 速で加速しながら走行(アクセル 0.8)。地面は土")
    n = int(14.0 * FS)
    t = np.arange(n) / FS
    ped = np.zeros(n)
    ped[(t >= 1.0) & (t < 5.0)] = 1.0
    ped[(t >= 7.0) & (t < 9.0)] = 0.3
    ped[(t >= 10.5) & (t < 12.5)] = -1.0
    sc["traverse"] = dict(dt=dict(pre=1.5, duration=14.0, throttle=[(0, 0.0), (0.5, 0.42)],
                                  pedal=[(0, 0)], gear0=0, note=""),
                          pedal_turret=ped,
                          note="停止して中立、エンジン約 2,600 rpm(アクセル 0.42)で油圧旋回: 1〜5 s 右へ最大 → 7〜9 s 低速 → 10.5〜12.5 s 左へ最大")
    # 2026-12-17, 本拠の判断 8: the drivetrain's steady 7th / 8th scenes
    sc["cruise7"] = dict(dt=dict(DS.SCENARIOS["08_7th_27kmh"]), pedal_turret=None,
                         note="7 速で全開の走行(約 27 km/h、調速機で 約 2,690 rpm)。地面は土")
    sc["cruise8"] = dict(dt=dict(DS.SCENARIOS["09_8th_40kmh"]), pedal_turret=None,
                         note="8 速で全開の走行(約 37〜40 km/h、加速しながら)。地面は土")
    # 2026-12-18 (本拠レビュー v3): the turret smoke extractor (electric fan) at idle
    a = dict(DS.SCENARIOS["05_idle_neutral"])
    n = int(a["duration"] * FS)
    t = np.arange(n) / FS
    sw = ((t >= 1.0) & (t < 6.0)).astype(float)
    sc["smoke_fan"] = dict(dt=a, pedal_turret=None, smoke=sw,
                           note="中立でアイドリング、1 s で砲塔の排煙装置(電動扇)を入れ、6 s で切る。4 s でクラッチペダル")
    return sc


def build_sources(name, sc, ground="soil"):
    from dtsound import scenarios as DS
    a = dict(sc["dt"])
    pre = a.pop("pre")
    a.pop("note", None)
    tr, src, ev = S.drivetrain(DS.shifted(pre, **a), pre)
    n = len(tr["w0"])
    info = {"engine_rpm_mean": round(float(np.mean(tr["w0"]) / RPM)),
            "engine_rpm_range": [round(float(tr["w0"].min() / RPM)), round(float(tr["w0"].max() / RPM))],
            "speed_kmh_range": [round(float(tr["vx"].min() * 3.6), 1), round(float(tr["vx"].max() * 3.6), 1)],
            "gears": sorted({int(g) for g in tr["gear"][::FS // 10]}),
            "duration_s": round(n / FS, 2)}
    e, einfo = S.engine(tr)
    info.update(einfo)
    src += e
    v = np.abs(tr["vx"])
    if v.max() > 0.05:
        src += S.track(v, ground=ground, seed=5)
    src += S.aux(tr["w0"], sc["pedal_turret"], smoke=sc.get("smoke"))
    # weapons have their own scenes (gun, mg) since 2026-12-17 v2: see run()
    return src, info, n


# ------------------------------------------------------------------ mixing
def _H(I, s, pe):
    if s.kind == "int_ac":
        return I.H_int(s.pos, pe, s.meta.get("solid") if s.meta else None)
    if s.kind == "force":
        return I.H_force(s.panel, s.pos, pe)
    if s.kind == "bay_ac":
        return I.H_bay(s.pos, pe)
    if s.kind == "ext_ac":
        return I.H_ext(s.pos, pe)
    if s.kind == "aperture":
        m = s.meta
        return I.H_aperture(m["opening"], pe, toward=m.get("toward"), radius=m.get("radius"))
    raise ValueError(s.kind)


def _crew_positions():
    """Ear positions (head centre) from the common vehicle frame (../tank_common/vframe.py,
    tank_hull_model/out/sources.json crew_ears, turret 0 deg). Falls back to params crew."""
    import importlib.util
    f = PROJ / "tank_common" / "vframe.py"
    try:
        spec = importlib.util.spec_from_file_location("vframe", f)
        vf = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(vf)
        Fr = vf.load()
        return {c: tuple(Fr.source(c)) for c in CREW}, "tank_common/vframe.py (sources.json crew_ears)"
    except Exception as e:                       # noqa: BLE001
        print("vframe not readable, using params crew:", e, flush=True)
        return {c: tuple(P("crew", c)) for c in CREW}, "params/interior.yaml crew"


def ears(pos):
    d = P("crew", "ear_half_spacing")
    p = np.asarray(pos, float)
    return p + [0, d, 0], p - [0, d, 0]          # facing +X: left ear is +Y


SILENT_PA = 1e-9     # a source whose signal never exceeds this (Pa or Pa*m) is not computed


def _workers():
    return max(1, int(os.environ.get("ISOUND_WORKERS", str(min(os.cpu_count() or 1, 5)))))


def render_positions(src, n, I, positions, head_out=None, workers=None, skip_silent=True, stats=None):
    """-> {pos_name: (stereo (n,2), {group: Leq dB})}

    2026-12-18 (本拠 review v3, answer 5: the interior's cost): each listening position runs
    on its own thread (workers, default ISOUND_WORKERS or min(cores, 5); numpy's FFT and the
    matrix products release the GIL), and sources that are silent over the whole clip
    (|x| <= SILENT_PA) are skipped. The result is the same as before (the sum over sources
    does not depend on the order up to rounding). positions may hold one crew only (the
    player): run(crew=[...]). stats (dict) gets the number of sources computed / skipped."""
    from concurrent.futures import ThreadPoolExecutor
    N = 1 << int(math.ceil(math.log2(n + PA.NFFT)))
    live = [s for s in src if not (skip_silent and float(np.max(np.abs(s.sig[:n]), initial=0.0)) <= SILENT_PA)]
    if stats is not None:
        stats["sources_computed"] = len(live)
        stats["sources_skipped_silent"] = len(src) - len(live)

    def one(item):
        k, pos = item
        acc = {}
        for s in live:
            if head_out is not None and k == head_out and s.kind != "ext_ac":
                continue
            X = np.fft.rfft(s.sig[:n], N)
            for ch, pe in enumerate(ears(pos)):
                H = PA.H_head_out(s.pos, pe) if (head_out is not None and k == head_out) else _H(I, s, pe)
                h = np.fft.irfft(H, PA.NFFT)
                key = (s.group, ch)
                acc[key] = acc.get(key, 0) + X * np.fft.rfft(h, N)
        y = np.zeros((n, 2))
        groups = {}
        for (grp, ch), Y in acc.items():
            yi = np.fft.irfft(Y, N)[:n]
            y[:, ch] += yi
            groups[grp] = groups.get(grp, 0) + float(np.mean(yi ** 2)) / 2
            ga = a_weight(yi[int(0.3 * FS):])
            groups[grp + "_A"] = groups.get(grp + "_A", 0) + float(np.mean(ga ** 2)) / 2
        return k, (y, {g: round(10 * math.log10(v / 4e-10 + 1e-30), 1) for g, v in groups.items()})

    items = list(positions.items())
    nw = min(workers or _workers(), len(items))
    if nw <= 1:
        return dict(one(it) for it in items)
    with ThreadPoolExecutor(max_workers=nw) as ex:
        return dict(ex.map(one, items))


def a_weight(x):
    """A-weighting (IEC 61672 poles, bilinear) for the report levels."""
    from scipy.signal import bilinear_zpk, zpk2sos
    f1, f2, f3, f4 = 20.598997, 107.65265, 737.86223, 12194.217
    z = [0, 0, 0, 0]
    p = [-2 * np.pi * f1] * 2 + [-2 * np.pi * f2, -2 * np.pi * f3] + [-2 * np.pi * f4] * 2
    k = (2 * np.pi * f4) ** 2 * 10 ** (1.9997 / 20)
    zd, pd, kd = bilinear_zpk(z, p, k, FS)
    return sosfilt(zpk2sos(zd, pd, kd), x, axis=0)


def levels(y):
    skip = int(0.3 * FS)
    yy = y[skip:]
    L = 10 * math.log10(np.mean(yy ** 2) / 4e-10)
    La = 10 * math.log10(np.mean(a_weight(yy) ** 2) / 4e-10)
    # loudest 1 s (fast-ish)
    sec = [10 * math.log10(np.mean(yy[i:i + FS] ** 2) / 4e-10) for i in range(0, max(len(yy) - FS, 1), FS // 2)]
    oct_ = {}
    Y = np.abs(np.fft.rfft(yy.mean(1))) ** 2
    f = np.fft.rfftfreq(len(yy), 1 / FS)
    for fc in (31.5, 63, 125, 250, 500, 1000, 2000, 4000, 8000):
        m = (f >= fc / 2 ** 0.5) & (f < fc * 2 ** 0.5)
        oct_[str(fc)] = round(10 * math.log10(2 * Y[m].sum() / len(yy) ** 2 / 4e-10 + 1e-30), 1)
    return {"Leq_dB": round(L, 1), "LAeq_dB": round(La, 1), "Lmax_1s_dB": round(max(sec), 1), "octave_dB": oct_}


def headset(y, seed=0):
    Hs = PA.headset_filter()
    N = 1 << int(math.ceil(math.log2(len(y) + PA.NFFT)))
    h = np.fft.irfft(Hs * np.exp(-1j * PA.W * 0.002), PA.NFFT)          # 2 ms delay keeps it causal
    out = np.stack([np.fft.irfft(np.fft.rfft(y[:, c], N) * np.fft.rfft(h, N), N)[:len(y)] for c in range(2)], 1)
    lo, hi = P("headset", "intercom_band")
    rng = np.random.default_rng(seed)
    hiss = sosfilt(butter(2, [lo, hi], "band", fs=FS, output="sos"), rng.standard_normal(len(y)))
    hiss *= 2e-5 * 10 ** (P("headset", "intercom_hiss_db") / 20) / (hiss.std() + 1e-12)
    return out + hiss[:, None]


def write(name, y, meta, report, full_scale=FULL_SCALE_PA):
    OUT.mkdir(exist_ok=True)
    peak = float(np.abs(y).max())
    x = np.clip(y / full_scale, -1, 1)
    wavfile.write(OUT / f"{name}.wav", FS, (x * (2 ** 31 - 1)).astype(np.int32))
    lv = levels(y)
    lv.update(meta)
    lv["peak_Pa"] = round(peak, 2)
    lv["clipped"] = bool(peak > full_scale)
    if full_scale != FULL_SCALE_PA:
        lv["full_scale_Pa"] = full_scale
    report["files"][name] = lv
    print(f"  {name}: Leq {lv['Leq_dB']} dB, LAeq {lv['LAeq_dB']} dB(A), peak {peak:.1f} Pa", flush=True)


def run(only=None, crew_only=None):
    """only: scene names (None = all). crew_only: crew names to compute (None = all five; the
    player alone, e.g. ["driver"], since 2026-12-18 本拠 review v3 answer 5). Also
    ISOUND_CREW=driver,commander."""
    t0 = time.time()
    if crew_only is None and os.environ.get("ISOUND_CREW"):
        crew_only = [c.strip() for c in os.environ["ISOUND_CREW"].split(",") if c.strip()]
    rep_path = OUT / "render_report.json"
    report = json.loads(rep_path.read_text(encoding="utf-8")) if (only and rep_path.exists()) else {"files": {}, "scenes": {}}
    report["full_scale_Pa"] = FULL_SCALE_PA
    report["note"] = "WAV は全ファイル共通の倍率(フルスケール = full_scale_Pa)。Leq は 0.3 s 以降の左右平均"
    I_closed = PA.Interior({})
    I_open = PA.Interior(OPEN_MARCH)
    crew, crew_src = _crew_positions()
    if crew_only:
        bad = [c for c in crew_only if c not in crew]
        if bad:
            raise ValueError(f"unknown crew {bad}; choose from {list(crew)}")
        crew = {c: crew[c] for c in crew_only}
    report["track_model"] = S.TRACK_ROOT
    report["crew_positions"] = {"source": crew_src, "frame": "vehicle (tank_common/vehicle_frame.yaml)",
                                "m": {c: [round(v, 3) for v in p] for c, p in crew.items()}}
    for name, sc in _scripts().items():
        if only and name not in only:
            continue
        src, info, n = build_sources(name, sc)
        info["note"] = sc["note"]
        info["n_sources"] = len(src)
        report["scenes"][name] = info
        print(name, info, f"{time.time() - t0:.0f} s", flush=True)
        res = render_positions(src, n, I_closed, crew)
        for c, (y, g) in res.items():
            write(f"{name}__{c}", y, {"scene": name, "crew": c, "hatches": "closed", "groups_Leq_dB": g}, report)
        if name == "drive":
            for c in [c for c in ("driver", "commander") if c in crew]:
                write(f"{name}__{c}__headset", headset(res[c][0]),
                      {"scene": name, "crew": c, "hatches": "closed", "headset": True}, report)
            pos = dict(crew)
            if "commander" in crew:
                pos["commander_head_out"] = P("crew", "head_out")
            res2 = render_positions(src, n, I_open, pos, head_out="commander_head_out")
            for c, (y, g) in res2.items():
                if c == "commander_head_out":
                    y = y + P("head_out", "interior_leak") * res2["commander"][0]
                write(f"{name}__{c}__hatches_open", y,
                      {"scene": name, "crew": c, "hatches": "open (commander, loader, driver, radio)",
                       "groups_Leq_dB": g}, report)
        print(name, "done", f"{time.time() - t0:.0f} s", flush=True)
    # 2026-12-17 本拠 review v2 T2: the weapon thread's interior sources (turret 0 deg)
    for wname, groups, variants in (("gun", ["main_gun_mechanism", "turret_armor", "aperture"],
                                     (("closed", I_closed), ("loader_open", None))),
                                    ("mg", ["mg34_coax", "mg34_hull"], (("closed", I_closed),))):
        if only and wname not in only:
            continue
        for hv, I in variants:
            src = S.weapons(None, groups, hatch="open" if hv == "loader_open" else "closed")
            if not src:
                print("no tank_weapon_sound interior_sources.json: skip", wname)
                break
            if I is None:
                I = PA.Interior({"loader_hatch": 1.0})
            n = len(src[0].sig)
            report["scenes"][wname] = {"note": WEAPON_NOTE[wname], "n_sources": len(src), "duration_s": n / FS,
                                       "sources": "tank_weapon_sound/out/interior_sources/interior_sources.json"}
            res = render_positions(src, n, I, crew)
            for c, (y, g) in res.items():
                suffix = "" if hv == "closed" else "__loader_hatch_open"
                write(f"{wname}__{c}{suffix}", y,
                      {"scene": wname, "crew": c, "hatches": "closed" if hv == "closed" else "loader hatch open",
                       "groups_Leq_dB": g, "groups_peak_note": "Leq over the whole file"}, report,
                      full_scale=WEAPON_FULL_SCALE_PA)
        print(wname, "done", f"{time.time() - t0:.0f} s", flush=True)
    report["interior_closed"] = {"volume_m3": round(I_closed.V, 2), "surface_m2": round(I_closed.S, 1),
                                 "helmholtz_hz": round(I_closed.f_helm, 1),
                                 "T60_s": {str(f): round(float(np.interp(f, PA.F, I_closed.T60)), 2)
                                           for f in (63, 125, 250, 500, 1000, 2000, 4000)},
                                 "first_modes_hz": [round(float(x), 1) for x in I_closed.md["f"][1:13]]}
    report["interior_open"] = {"helmholtz_hz": round(I_open.f_helm, 1),
                               "T60_s": {str(f): round(float(np.interp(f, PA.F, I_open.T60)), 2)
                                         for f in (63, 125, 250, 500, 1000, 2000, 4000)}}
    rep_path.write_text(json.dumps(report, ensure_ascii=False, indent=1), encoding="utf-8")
    print("all done", f"{time.time() - t0:.0f} s")


if __name__ == "__main__":
    a = sys.argv[1:]
    co = None
    if "--crew" in a:                    # python3 -m isound.render drive --crew driver[,commander]
        i = a.index("--crew")
        co = a[i + 1].split(",")
        a = a[:i] + a[i + 2:]
    run(a or None, co)
