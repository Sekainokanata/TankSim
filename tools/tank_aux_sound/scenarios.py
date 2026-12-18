"""Render the listening WAVs into out/ and write out/render_report.json.

  python3 scenarios.py            (about 1 to 2 min on one core)

The engine itself is NOT in these files (other folders make it), so each
file holds only the auxiliary sounds. Loudness compares between files of the
same listening position (one common gain per position).
"""
from __future__ import annotations

import json
import math
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from auxsound import fan, generator, render, smoke_fan, turret  # noqa: E402
from auxsound.params import FS  # noqa: E402

RPM = 2 * math.pi / 60


def t_axis(sec):
    return np.arange(int(sec * FS)) / FS


def smooth(x, tau=0.15):
    a = math.exp(-1 / (tau * FS))
    from scipy.signal import lfilter
    return lfilter([1 - a], [1, -a], x, zi=[x[0] * a])[0]


def fans(rpm_e, stage, clutch=(None, None)):
    src, info = fan.render(rpm_e * RPM, stage, clutch)
    info = {k: v for k, v in info.items() if not k.startswith("_")}
    return src, info


def scene_list():
    S = {}
    # ---- cooling fans
    for st in (1, 2):
        for tag, rpm in (("idle", 800.0), ("high", 2500.0)):
            t = t_axis(6)
            S[f"fan_stage{st}_{tag}"] = ("fan", dict(rpm=np.full(len(t), rpm), stage=st),
                                         f"冷却ファン {st}段、エンジン {rpm:.0f} rpm 一定")
    t = t_axis(12)
    S["fan_stage1_sweep"] = ("fan", dict(rpm=np.interp(t, [0, 1, 6, 8, 12], [800, 800, 2600, 2600, 800]), stage=1),
                             "冷却ファン 1段、エンジン 800 → 2600 → 800 rpm")
    t = t_axis(12)
    S["fan_stage_switch_2000rpm"] = ("fan", dict(rpm=np.full(len(t), 2000.0), stage=[(3.0, 2), (8.0, 1)]),
                                     "エンジン 2000 rpm、冷却ファン 1段で始め 3 s で 2段、8 s で 1段に戻す(実行中の切り替え、本拠レビュー v4。"
                                     "フランジの比が段で変わり、片側ごとの滑り継手が滑りながらファンを新しい回転へ運ぶ)")
    t = t_axis(10)
    c = np.where((t > 2.0) & (t < 6.0), 0.0, 1.0)
    S["fan_clutch_off_on"] = ("fan", dict(rpm=np.full(len(t), 2000.0), stage=1, clutch=(c, c)),
                              "エンジン 2000 rpm、2 s で両側のファンの継手を切り 6 s で再び入れる(空転で減速、滑りながら再加速)")
    # ---- hydraulic traverse
    t = t_axis(16)
    ped = np.zeros(len(t))
    ped[(t >= 1.0) & (t < 5.0)] = 1.0           # full right
    ped[(t >= 7.0) & (t < 9.0)] = 0.3           # slow lay
    ped[(t >= 10.5) & (t < 12.5)] = -1.0        # full left ...
    ped[(t >= 12.5) & (t < 13.3)] = 1.0         # ... snapped to full right: braking against the relief valve
    S["traverse_hyd_2000rpm"] = ("turret", dict(rpm=np.full(len(t), 2000.0), pedal=ped, manual=0),
                                 "油圧旋回、エンジン 2000 rpm: 待機 → 右へ最大 4 s → 停止 → 低速 → 左最大 → 右へ踏み替え(安全弁が開く) → 停止")
    t = t_axis(10)
    ped = np.zeros(len(t))
    ped[(t >= 1.0) & (t < 7.0)] = 1.0
    S["traverse_hyd_idle"] = ("turret", dict(rpm=np.full(len(t), 800.0), pedal=ped, manual=0),
                              "油圧旋回、アイドル 800 rpm: 速度はエンジン回転に比例して 2.4°/s")
    # ---- manual traverse (engine off)
    t = t_axis(14)
    hw_rpm = np.interp(t, [0, 1.0, 1.5, 6.0, 6.5, 10.5, 11.0, 14], [0, 0, 60, 60, 100, 100, 0, 0])
    S["traverse_manual"] = ("turret", dict(rpm=np.zeros(len(t)), pedal=np.zeros(len(t)), manual=1,
                                           hand=np.cumsum(hw_rpm / 60 * 2 * math.pi) / FS,
                                           events=[(0.5, "release"), (12.0, "snap")]),
                            "手動旋回(エンジン停止): 固定ピンを外す → ハンドル 60 rpm → 100 rpm → 止めて固定ピンを入れる")
    # ---- generator
    t = t_axis(10)
    S["generator_sweep"] = ("gen", dict(rpm=np.interp(t, [0, 1, 4, 6, 9, 10], [800, 800, 2200, 2200, 800, 800])),
                            "発電機、エンジン 800 → 2200 → 800 rpm(約 950 rpm で継電器が入り、約 860 rpm で切れる)")
    # ---- turret smoke extractor (electric, 2026-12-18 本拠レビュー v3)
    t = t_axis(12)
    S["smoke_fan_on_off"] = ("smoke", dict(rpm=np.zeros(len(t)), switch=((t >= 1.0) & (t < 7.0)).astype(float)),
                             "砲塔の排煙装置(電動の換気扇、エンジン停止): 1 s でスイッチを入れ(0.6 s で定格の 63 %、2,800 rpm)、7 s で切る(3 s で半分の回転)。砲塔 0°")
    # ---- everything at idle
    t = t_axis(8)
    S["all_aux_idle"] = ("all", dict(rpm=np.full(len(t), 800.0), pedal=np.where((t > 3) & (t < 6), 1.0, 0.0)),
                         "補機すべて、アイドル 800 rpm(ファン 1段 + 発電機 + 油圧旋回 3 s)")
    return S


def run_scene(kind, a):
    rpm = np.asarray(a["rpm"], float)
    n = len(rpm)
    info = {}
    if kind == "fan":
        src, info = fans(rpm, a["stage"], a.get("clutch", (None, None)))
    elif kind == "gen":
        src, info = generator.render(rpm * RPM)
    elif kind == "smoke":
        src, info = smoke_fan.render(a["switch"])
    elif kind in ("turret", "all"):
        man = np.full(n, float(a.get("manual", 0)))
        src, sim = turret.render(rpm * RPM, smooth(a["pedal"], 0.05), man, a.get("hand", np.zeros(n)),
                                 a.get("events", ()))
        info = {"turret_rate_deg_s_max": round(float(np.degrees(np.abs(sim["w_t"]).max())), 2),
                "pressure_MPa_max": round(float(np.abs(sim["p"]).max() / 1e6), 2),
                "relief_open_s": round(float((np.abs(sim["q_relief"]) > 0).sum() / FS), 3),
                "turret_angle_deg_end": round(float(np.degrees(sim["th_t"][-1])), 2)}
        if kind == "all":
            s2, _ = fans(rpm, 1)
            s3, _ = generator.render(rpm * RPM)
            src = {**src, **s2, **s3}
    return src, info


def main(only=None):
    t0 = time.time()
    mixes, extra = {}, {"scenes": {}}
    for name, (kind, a, desc) in scene_list().items():
        if only and name not in only:
            continue
        src, info = run_scene(kind, a)
        ears = {"fan": ("exterior_rear", "interior"), "gen": ("exterior_rear", "interior"),
                "turret": ("exterior_side", "interior"), "smoke": ("exterior_side", "interior"), "all": ("exterior_rear", "exterior_side", "interior")}[kind]
        for ear in ears:
            mixes[f"{name}_{ear}"] = render.mix(src, ear)
        src_db = {k: round(float(20 * np.log10(np.sqrt((v ** 2).mean()) / 2e-5 + 1e-12)), 1) for k, v in src.items()}
        extra["scenes"][name] = {"description": desc, "info": info, "source_leq_db_at_1m": src_db}
        print(f"{name}: {time.time() - t0:.0f} s", flush=True)
    rep = render.write(mixes, extra)
    (render.OUT / "render_report.json").write_text(json.dumps(rep, ensure_ascii=False, indent=1, default=float), encoding="utf-8")
    print("done", time.time() - t0)


if __name__ == "__main__":
    main(sys.argv[1:] or None)
