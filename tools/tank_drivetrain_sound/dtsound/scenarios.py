"""Listening scenarios -> out/*.wav and out/render_report.json.

Each scenario simulates a pre-roll (launch and earlier shifts that are not
part of the clip), then renders only the clip. Run:
    python3 -m dtsound.scenarios            (all)
    python3 -m dtsound.scenarios 01 03      (by number)
Times in the scripts are clip times; pre-roll is added in front."""
from __future__ import annotations

import json
import sys
import time

import numpy as np

from . import render as RD
from .params import FS
from .sequence import Script, simulate

LEAD = 1.0      # s rendered before the clip so filters, modes and loose gears settle


def shifted(pre, **kw):
    """Script whose breakpoints are given in clip time; pre = pre-roll (s)."""
    def sh(pts):
        return [(t + pre, v) for t, v in pts]
    s = Script(duration=kw.pop("duration") + pre)
    for k in ("throttle", "pedal", "brake"):
        setattr(s, k, sh(kw.pop(k, [(0, 0.0)])))
    s.shifts = [(t + pre, g) for t, g in kw.pop("shifts", [])]
    s.steer = [(t + pre, c) for t, c in kw.pop("steer", [])]
    for k, v in kw.items():
        setattr(s, k, v)
    return s


# launch in pre-roll: pedal down, 1st, pedal up with throttle (ends ~ +7 s moving in 1st)
LAUNCH_T = [(0, 0), (2.5, 0), (3.0, 0.45), (5, 0.6), (6, 0.8)]
LAUNCH_P = [(0, 0), (0.2, 1), (2.5, 1), (5.0, 0)]


def _pre(points, clip_pts, pre):
    """Pre-roll points (absolute) followed by clip points (clip time)."""
    return [(t - pre, v) for t, v in points] + list(clip_pts)


SCENARIOS = {
    "01_launch": dict(
        pre=1.5, duration=13.0,
        throttle=[(0, 0), (4.0, 0), (4.6, 0.4), (8, 0.6), (9, 0.8)],
        pedal=[(0, 0), (1.6, 0), (1.9, 1), (4.0, 1), (6.8, 0)],
        shifts=[(2.4, 1)], gear0=0,
        note="アイドリング(中立、クラッチ接続)→ペダルを踏む → 1 速へ(変速の手順)→ ペダルを離して発進 → 1 速で加速"),
    "02_shift_1-2-3": dict(
        pre=8.0, duration=16.0,
        throttle=_pre(LAUNCH_T, [(0, 0.8)], 8.0),
        pedal=_pre(LAUNCH_P, [(0, 0)], 8.0),
        shifts=[(-7.6, 1), (3.0, 2), (9.0, 3)], gear0=0,
        note="1 速で走行中 → 3 s で 2 速、9 s で 3 速(OLVAR の油圧変速、アクセルは踏んだまま)"),
    "03_turn": dict(
        pre=11.0, duration=15.0,
        throttle=_pre(LAUNCH_T, [(0, 0.8)], 11.0),
        pedal=_pre(LAUNCH_P, [(0, 0)], 11.0),
        shifts=[(-10.6, 1), (-3.0, 2)], gear0=0,
        steer=[(2.0, "LB"), (6.0, None), (8.5, "RC"), (12.5, None)],
        note="2 速で直進 → 2 s〜6 s 左へ小さい半径(B のクラッチ、2 速で約 5.5 m)→ 8.5 s〜12.5 s 右へ大きい半径(C のクラッチ、約 16 m)"),
    "04_brake": dict(
        pre=17.0, duration=10.0,
        throttle=_pre(LAUNCH_T, [(0, 0.8), (2.0, 0.8), (2.3, 0.0)], 17.0),
        pedal=_pre(LAUNCH_P, [(0, 0), (2.2, 0), (2.5, 1)], 17.0),
        brake=[(0, 0), (2.5, 0), (3.0, 0.5), (6.0, 0.9)],
        shifts=[(-16.6, 1), (-9.0, 2), (-3.0, 3)], gear0=0,
        note="3 速で走行 → 2.3 s アクセルを戻しペダルを踏む → 2.5 s からブレーキ(左右とも)→ 停止"),
    "05_idle_neutral": dict(
        pre=1.5, duration=8.0,
        throttle=[(0, 0)],
        pedal=[(0, 0), (4.0, 0), (4.4, 1)],
        gear0=0,
        note="中立でアイドリング(クラッチ接続: 遊び歯車の打音)→ 4 s でペダルを踏む(変速機が止まって静かになる)"),
    "06_pivot": dict(
        pre=1.5, duration=10.0,
        throttle=[(0, 0), (1.0, 0), (1.5, 0.6), (7.0, 0.6), (7.5, 0.0)],
        steer=[(1.2, "LC"), (7.5, None)],
        gear0=0,
        note="中立のまま左の C のクラッチで超信地旋回(左右の履帯が逆向き。英軍資料の「入口 117 回転で出力 1 回転」に合わせて C を使う。1 周 約 95 秒)"),
    "07_reverse": dict(
        pre=1.5, duration=12.0,
        throttle=[(0, 0), (5.0, 0), (5.6, 0.35), (12, 0.4)],
        pedal=[(0, 0), (1.0, 0), (1.3, 1), (5.0, 1), (7.5, 0)],
        shifts=[(1.8, -1)], gear0=0,
        note="停止・中立 → ペダルを踏んで前後進レバーを後進へ → ペダルを離して後退"),
}


def _cruise(gear, pre, duration, note):
    """Launch, run up through the gears at full throttle in the pre-roll
    (shift every 4.5 s, +1 s per gear above 2nd), then the clip in `gear`."""
    t = [-pre + 0.4]
    for g in range(2, gear + 1):
        t.append(-pre + 0.4 + 4.5 * (g - 1) + (g - 2) * 1.0)
    return dict(pre=pre, duration=duration,
                throttle=_pre(LAUNCH_T, [(0, 1.0)], pre),
                pedal=_pre(LAUNCH_P, [(0, 0)], pre),
                shifts=list(zip(t, range(1, gear + 1))), gear0=0, note=note)


# 2026-12-17, 本拠の判断 8: steady full-throttle running in 7th and 8th
SCENARIOS["08_7th_27kmh"] = _cruise(
    7, 40.0, 10.0, "7 速で全開の走行(約 27 km/h、エンジンは調速機で 約 2,690 rpm)。本拠の判断 8 で追加")
SCENARIOS["09_8th_40kmh"] = _cruise(
    8, 60.0, 10.0, "8 速で全開の走行(約 37〜40 km/h、加速しながら)。本拠の判断 8 で追加")


def cut(tr, events, t0):
    k = max(int(t0 * FS), 0)
    tr2 = {name: v[k:] for name, v in tr.items()}
    ev2 = [(t - k / FS, n, v) for t, n, v in events if t >= k / FS]
    return tr2, ev2


def run(names=None):
    mixes, report = {}, {"scenarios": {}}
    for name, sc in SCENARIOS.items():
        if names and not any(name.startswith(x) for x in names):
            continue
        sc = dict(sc)
        pre, note = sc.pop("pre"), sc.pop("note")
        t_wall = time.time()
        script = shifted(pre, **sc)
        tr, ev = simulate(script)
        tr, ev = cut(tr, ev, pre - LEAD)
        p, stems = RD.sources(tr, ev)
        k = int(LEAD * FS)
        p = {s: x[k:] for s, x in p.items()}
        ev_clip = [(round(t - LEAD, 3), n, round(float(v), 2)) for t, n, v in ev if t >= LEAD and n != "ratchet"]
        n_ratchet = sum(1 for _, n, _ in ev if n == "ratchet")
        for where in ("exterior", "interior"):
            mixes[f"{name}_{where}"] = RD.mix(p, where)
        trc = {s: x[k:] for s, x in tr.items()}
        secs = np.arange(0, len(trc["w0"]) / FS, 1.0)
        report["scenarios"][name] = {
            "note": note,
            "per_second": [{"t": float(t),
                            "engine_rpm": round(float(trc["w0"][int(t * FS)] * 60 / 2 / np.pi)),
                            "speed_kmh": round(float(trc["vx"][int(t * FS)] * 3.6), 2),
                            "yaw_deg_s": round(float(np.degrees(trc["wpsi"][int(t * FS)])), 1),
                            "gear": int(trc["gear"][int(t * FS)])} for t in secs],
            "events": ev_clip[:80],
            "ratchet_ticks": n_ratchet,
            "source_rms": {s: round(v, 4) for s, v in stems.items()},
            "wall_s": round(time.time() - t_wall, 1),
        }
        print(name, "done", report["scenarios"][name]["wall_s"], "s", flush=True)
    rep = RD.write(mixes)
    report.update(rep)
    (RD.OUT / "render_report.json").write_text(json.dumps(report, indent=1, ensure_ascii=False), encoding="utf-8")
    return report


if __name__ == "__main__":
    run(sys.argv[1:] or None)
