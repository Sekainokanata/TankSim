"""Checks the heat of the engine (UE/TankSim/Source/TankSim/Mechanism/EngineHeat.cpp) and writes the tables of the report.

usage: python sim/heat_check/check.py [out.md]     (numpy, PyYAML, cmake, a C++ compiler; about half a minute)

The loads of the drives come from sim/drive_check. All numbers of the tables are printed; what misses a target is listed at the end.
"""
from __future__ import annotations

import json
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "sim" / "out"
sys.path.insert(0, str(ROOT / "cad"))
from tiger_cad import engine_heat  # noqa: E402

DRIVE = json.loads((ROOT / "UE/TankSim/Content/TankSim/Rig/tiger131_rig.json").read_text(encoding="utf-8"))["drive"]
VALUES = engine_heat.values()
COLUMNS = ("t", "water", "oil", "pressure", "drag", "hot", "boils", "lost", "metal", "block", "right", "left", "lever", "air", "fan", "litres",
           "fuel", "work", "exhaust", "to_air", "surface", "steam", "stored")
missed: list[str] = []
lines: list[str] = []


def say(text: str = "") -> None:
    print(text)
    lines.append(text)


def want(good: bool, text: str) -> None:
    say(f"- {'合格' if good else '**不合格**'}: {text}")
    if not good:
        missed.append(text)


def built(name: str) -> Path:
    where = OUT / name
    for args in (["cmake", "-S", str(ROOT / "sim" / name), "-B", str(where)], ["cmake", "--build", str(where), "--config", "Release"]):
        subprocess.run(args, check=True, stdout=subprocess.DEVNULL)
    return next(p for p in (where / name, where / "Release" / f"{name}.exe", where / f"{name}.exe") if p.exists())


def heat(*words: str, values: dict | None = None) -> list[np.ndarray]:
    """The table of every "run" (or "speed"), columns as COLUMNS."""
    text = "".join(f"value {k} {len(v)} {' '.join(map(repr, v))}\n" for k, v in (VALUES | (values or {})).items()) + "\n".join(words) + "\n"
    r = subprocess.run([str(HEAT)], input=text, capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    return [np.array([[float(x) for x in row.split()] for row in part.strip().splitlines()]) for part in r.stdout.split("end\n")[:-1]]


def col(table: np.ndarray, name: str) -> np.ndarray:
    return table[:, COLUMNS.index(name)]


def when(table: np.ndarray, name: str, level: float) -> float:
    """s until it gets there (between the lines), or nan."""
    y, t = col(table, name), col(table, "t")
    k = int(np.argmax(y >= level - 1e-6))
    if y[k] < level - 1e-6:
        return float("nan")
    return float(t[k] if k == 0 else np.interp(level, y[k - 1:k + 1], t[k - 1:k + 1]))


# ------------------------------------------------------------------ loads --

def drive(ground: str, throttle: float, fan: int, end: float) -> np.ndarray:
    """t, speed, rpm, torque, gear"""
    out = subprocess.run([str(DRIVER), str(OUT / "heat_check" / "drive.txt"), ground, "t=0", f"fan={fan}", "hold=1", "auto=1", "gear=1",
                          f"throttle={throttle}", f"t={end}", "end=1"], capture_output=True, text=True, check=True).stdout.splitlines()
    head = out[0].split(",")
    at = [head.index(n) for n in ("t", "speed", "rpm", "torque", "gear")]
    return np.array([[float(row.split(",")[i]) for i in at] for row in out[1:]])


def losses(rpm, fan: int):
    """Friction and power of the fans as in FDrive::Drivetrain, N m"""
    return DRIVE["engine_friction"][0] + DRIVE["engine_friction_per_rpm"][0] * rpm, fan_power(rpm, fan) / np.maximum(rpm * np.pi / 30, 1)


def fan_power(rpm, fan: int):
    return (DRIVE["fan_power"][fan - 1] if fan else 0.0) * (rpm / DRIVE["fan_ref_rpm"][0]) ** 3


def fuel(rpm, torque, fan: int):
    loss, aux = losses(rpm, fan)
    return np.clip((torque + loss + aux) / (np.interp(rpm, DRIVE["curve_rpm"], DRIVE["curve_nm"]) + loss), 0, 1)


def load(q: np.ndarray, fan: int, tail: float = 20.0) -> str:
    """The last seconds of a drive, to be played round and round"""
    q = q[-int(tail * 50):]
    f = fuel(q[:, 2], q[:, 3], fan)
    return f"load {len(q)}\n" + "\n".join(f"{r:.2f} {m:.1f} {g:.5f} {v:.4f}" for (_, v, r, m, _), g in zip(q, f))


def idle(rpm: float, fan: int) -> str:
    return f"idle {rpm} {fan_power(rpm, fan)}"


def mean(q: np.ndarray, tail: float = 20.0) -> tuple[float, float, float, str]:
    q = q[-int(tail * 50):]
    gears = sorted({int(g) for g in q[:, 4]})
    return q[:, 1].mean() * 3.6, q[:, 2].mean(), (q[:, 3] * q[:, 2]).mean() * np.pi / 30 / 1000, "/".join(map(str, gears))


def flat_at(kmh: float, fan: int) -> tuple[np.ndarray, float]:
    """The steady part of a drive on the road at this speed: the throttle by regula falsi"""
    tried = {}
    for throttle in (0.80, 0.90):
        tried[throttle] = drive("flat", throttle, fan, 60)
    for _ in range(4):
        x = sorted(tried, key=lambda k: abs(mean(tried[k])[0] - kmh))[:2]
        v = [mean(tried[k])[0] for k in x]
        if abs(v[0] - kmh) < 0.4 or v[0] == v[1]:
            break
        throttle = float(np.clip(x[0] + (kmh - v[0]) * (x[1] - x[0]) / (v[1] - v[0]), 0.3, 1))
        tried[throttle] = drive("flat", throttle, fan, 60)
    best = min(tried, key=lambda k: abs(mean(tried[k])[0] - kmh))
    return tried[best], best


# ------------------------------------------------------------------- main --

HEAT, DRIVER = built("heat_check"), built("drive_check")
(OUT / "heat_check" / "drive.txt").write_text("".join(f"{k} {len(v)} {' '.join(map(repr, v))}\n" for k, v in DRIVE.items()), encoding="utf-8")
CASES = {"道路 約 30 km/h": None, "最高速(平らな道、全開)": "flat", "乾いた畑、全開": "soil:1:flat", "軟らかい土、全開": "soil:2:flat", "15° の坂、全開": "slope:15", "20° の坂、全開": "slope:20"}
with ThreadPoolExecutor(4) as pool:
    jobs = {(n, f): pool.submit(drive, g, 1, f, 60 if n.startswith("軟") else 50 if "°" in n else 70) if g else pool.submit(flat_at, 30, f) for n, g in CASES.items() for f in (1, 2)}
    DRIVES = {k: j.result() if CASES[k[0]] else j.result()[0] for k, j in jobs.items()}

say("### 計算の正しさ")
say()
run = "run {} {} {} {} {} {}".format
work = load(DRIVES["20° の坂、全開", 1], 1)
story = [f"place 15 0\n{idle(1000, 0)}\n" + run(600, "{0}", 0, 15, 0, 60), work + "\n" + run(1200, "{0}", 1, 40, -1, 60), f"{idle(0, 0)}\n" + run(1200, "{0}", 0, 40, -1, 60)]
steps = (0.001, 0.016, 0.1, 1.0)
with ThreadPoolExecutor(4) as pool:
    tables = list(pool.map(lambda d: np.vstack(heat(*(s.format(d) for s in story))), steps))
book = tables[1]
into = col(book, "fuel")
left = into - sum(col(book, n) for n in ("work", "exhaust", "to_air", "surface", "steam")) - (col(book, "stored") - 15 * sum(VALUES["store"]))
want(np.abs(left).max() < 1e-3 * into[-1], f"熱の収支のずれ 最大 {np.abs(left).max() / into[-1] * 100:.1e} %(目標 0.1 %)。冷えた始動 10 分、40 °C で 20° の坂 20 分、停止 20 分")
off = [max(np.abs(np.interp(col(tables[0], "t"), col(t, "t"), col(t, n)) - col(tables[0], n)).max() for n in ("water", "oil")) for t in tables[1:]]
want(max(off) < 0.5, "刻みによる水温と油温の差(1 ms に対して): " + "、".join(f"{d} s で {o:.2f} °C" for d, o in zip(steps[1:], off)) + "(目標 0.5 °C)。負荷は 20° の坂の 50 Hz の記録")
fast = float(heat("place 20 1", "speed 0.016")[0][0][0])
want(fast < 1.5, f"1 回の計算 {fast:.2f} µs(目標 1 µs くらい)")
pairs = np.array([[float(x) for x in row.split()] for row in subprocess.run([str(HEAT), "drive", str(OUT / "heat_check" / "drive.txt")], capture_output=True, text=True, check=True).stdout.splitlines()])
want(len(pairs) > 10 and np.abs(pairs[:, 1] - pairs[:, 2]).max() < 25, f"ピストンの仕事: Fuel ×(曲線 + 摩擦)と、TigerDrive の EngineTorque + 摩擦 + ファンの差 最大 {np.abs(pairs[:, 1] - pairs[:, 2]).max():.1f} N·m({len(pairs)} 点)")
wild = heat("place -30 0", idle(3000, 0), "run 5 5 0 -30 -1 0", idle(0, 0), "run 86400 3600 0 -30 -1 0", idle(1000, 2), "run 100000 1000 2 50 1 0")
want(all(np.isfinite(t).all() and col(t, "water").max() < 106 and col(t, "water").min() > -31 for t in wild), "極端な入力(-30 °C、1 回で 1 時間)でも値が壊れない")

say()
say("### 走りの負荷(sim/drive_check から。終わりの 20 秒の平均)")
say()
say("| 場面 | ファン | 速さ km/h | 回転 rpm | 軸の仕事 kW | 段 | 燃料 L/h | 100 km で L |")
say("|---|---|---|---|---|---|---|---|")
hour = {}
for (name, f), q in DRIVES.items():
    v, rpm, kw, gear = mean(q)
    t = heat("place 20 1", load(q, f), run(600, 0.02, f, 20, -1, 0))[0]
    hour[name, f] = col(t, "litres")[-1] * 6
    say(f"| {name} | {f} 段 | {v:.1f} | {rpm:.0f} | {kw:.0f} | {gear} | {hour[name, f]:.0f} | {hour[name, f] / v * 100:.0f} |")

say()
say("### 1. 暖機(外気 15 °C、1,000 rpm、負荷なし)")
say()
say("| ファン | 調節器 | 5 分後の水温 | 5 分後の油温 | 50 °C まで | 80 °C まで | 30 分後の水温 |")
say("|---|---|---|---|---|---|---|")
minutes = lambda s: "届かない" if np.isnan(s) else f"{s / 60:.1f} 分"  # noqa: E731
warming = {}
for f in (0, 1, 2):
    for r in (0, 1):
        t = warming[f, r] = heat("place 15 0", idle(1000, f), run(5400, 0.05, f, 15, r, 10))[0]
        say(f"| {'切' if f == 0 else f'{f} 段'} | {'閉' if r == 0 else '開'} | {np.interp(300, col(t, 't'), col(t, 'water')):.0f} °C | {np.interp(300, col(t, 't'), col(t, 'oil')):.0f} °C"
            f" | {minutes(when(t, 'water', 50))} | {minutes(when(t, 'water', 80))} | {np.interp(1800, col(t, 't'), col(t, 'water')):.0f} °C |")

say()
say("### 2〜5. 走り続けたときの水温(暖まった状態から 2 時間)")
say()
say("調節器は、全開(放熱器を全部使う)。「保てる」は、操縦手が調節器を絞って 80〜85 °C にできること。")
say()
say("| 場面 | 外気 | ファン | 落ち着く水温 | 油温 | 105 °C まで | 1 時間に失う水 | 調節器を操縦手が動かすと |")
say("|---|---|---|---|---|---|---|---|")
steady = {}


def settle(key):
    name, f, air = key
    q = load(DRIVES[name, f], f)
    return heat("place {} 1".format(air), q, run(7200, 0.1, f, air, 1, 5), "place {} 1".format(air), q, run(3600, 0.1, f, air, -1, 5))


keys = [(n, f, a) for n in CASES for a in (20, 40) for f in (1, 2)]
with ThreadPoolExecutor(4) as pool:
    for key, (t, kept) in zip(keys, pool.map(settle, keys)):
        steady[key] = t, kept
        name, f, air = key
        boil = when(t, "water", 105)
        water = col(t, "water")[-360:].mean()
        w = col(kept, "water")[-360:]
        lost = np.interp(3600, col(t, "t"), col(t, "lost"))
        say(f"| {name} | {air} °C | {f} 段 | {'沸く(105 °C)' if not np.isnan(boil) else f'{water:.0f} °C'} | {col(t, 'oil')[-360:].mean():.0f} °C | {'届かない' if np.isnan(boil) else minutes(boil)}"
            f" | {'0' if lost < 0.5 else f'{lost:.0f} L'} | {'保てる ' if 79.5 <= w.min() and w.max() <= 85.5 else ''}{w.min():.0f}〜{w.max():.0f} °C |")

say()
say("### 全開のまま、回転を一定にしたとき(高い段で坂を引っぱる場面。調節器は全開)")
say()
say("| 回転 rpm | 20 °C・1 段 | 20 °C・2 段 | 40 °C・1 段 | 40 °C・2 段 |")
say("|---|---|---|---|---|")


def pulls(key):
    rpm, air, f = key
    torque = np.interp(rpm, DRIVE["curve_rpm"], DRIVE["curve_nm"]) - losses(rpm, f)[1]
    t = heat(f"place {air} 1", f"load 1\n{rpm} {torque} 1 5", run(7200, 0.1, f, air, 1, 5))[0]
    boil = when(t, "water", 105)
    return f"{col(t, 'water')[-1]:.0f} °C" if np.isnan(boil) else f"{minutes(boil)}で沸く"


keys = [(r, a, f) for r in (1500, 2000, 2500) for a in (20, 40) for f in (1, 2)]
with ThreadPoolExecutor(4) as pool:
    cells = list(pool.map(pulls, keys))
for k, r in enumerate((1500, 2000, 2500)):
    say(f"| {r} | " + " | ".join(cells[4 * k:4 * k + 4]) + " |")

say()
say("### 6. 強く使った後に止める(ファン 1 段で 30 分走った後、30 分間)")
say()
say("| 止め方 | 止めた時 | 1 分後 | 2 分後 | 5 分後 | 10 分後 | 30 分後 | いちばん高い水温 | 失う水 |")
say("|---|---|---|---|---|---|---|---|---|")
stops = {}
for case, air, f in (("20° の坂、全開", 20, 1), ("15° の坂、全開", 20, 1), ("最高速(平らな道、全開)", 20, 1), ("20° の坂、全開", 40, 1)):
    for cool in (0, 60):
        parts = heat(f"place {air} 1", load(DRIVES[case, f], f), run(1800, 0.05, f, air, -1, 0), *((idle(1000, f), run(cool, 0.05, f, air, -1, 0)) if cool else ()), idle(0, 0), run(1800, 0.05, 0, air, -1, 5))
        t, before = parts[-1], parts[-2]
        was = float(col(parts[0], "water")[-1])
        w = col(t, "water")
        start = 1800 + cool
        at = [np.interp(start + s, col(t, "t"), w) for s in (60, 120, 300, 600, 1800)]
        lost = col(t, "lost")[-1] - col(before, "lost")[-1]
        stops[case, air, cool] = w.max(), lost, was
        say(f"| {case}、{air} °C、{'1,000 rpm で 1 分の後' if cool else 'すぐ'} | {col(before, 'water')[-1]:.0f} | " + " | ".join(f"{x:.0f}" for x in at) + f" | {w.max():.0f}{'(沸く)' if lost > 1e-3 else ''} | {lost:.2f} L |")

say()
say("### 7. 止めてから冷える時間(外気 20 °C、暖まった状態から)")
say()
t = heat("place 20 1", idle(0, 0), run(48 * 3600, 1, 0, 20, 1, 60))[0]
below = lambda n, x: float(np.interp(-x, -col(t, n), col(t, "t"))) / 3600  # noqa: E731
say("| | 60 °C まで | 40 °C まで | 30 °C まで | 25 °C まで(外気 + 5) |")
say("|---|---|---|---|---|")
for n, label in (("water", "水温計"), ("oil", "油")):
    say(f"| {label} | " + " | ".join(f"{below(n, x):.1f} 時間" for x in (60, 40, 30, 25)) + " |")
say()
say(f"水温の下がり方を時定数で言うと、82 → 40 °C で 約 {below('water', 40) / np.log((82 - 20) / 20):.1f} 時間(今の仮の値は 1 時間)。")

say()
say("### 油圧(kg/cm²)")
say()
say("| 回転 | " + " | ".join(f"油 {o} °C" for o in (15, 50, 80, 90, 100, 110)) + " | 今の仮の値 |")
say("|---|" + "---|" * 7)
now = lambda n: min(2.0 * n / 800 if n < 800 else 2.0 + 2.5 * (n - 800) / 1200, 5.5)  # noqa: E731
press = {}
for rpm in (800, 1000, 1200, 2000, 2500, 3000):
    row = []
    for o in (15, 50, 80, 90, 100, 110):
        p = col(heat(f"place {o} 0", idle(rpm, 0), run(0.001, 0.001, 0, o, 0, 0))[0], "pressure")[-1]
        press[rpm, o] = p
        row.append(f"{p:.1f}")
    say(f"| {rpm} | " + " | ".join(row) + f" | {now(rpm):.1f} |")

say()
say("### 冷えた油の摩擦")
say()
drags = {o: col(heat(f"place {o} 0", idle(1000, 0), run(0.001, 0.001, 0, o, 0, 0))[0], "drag")[-1] for o in (-20, 0, 15, 30, 50, 70, 85)}
say("| 油温 °C | " + " | ".join(map(str, drags)) + " |")
say("|---|" + "---|" * len(drags))
say("| 増える摩擦 N·m | " + " | ".join(f"{d:.0f}" for d in drags.values()) + " |")

say()
say("### 空気の量")
say()
say("| 回転 | 段 | ファン 1 個 m³/s | 空気 全部 kg/s | 音の計算の値(3.5 m³/s を回転に比例) |")
say("|---|---|---|---|---|")
blown = {}
for rpm in (1000, 2000, 3000):
    for f in (1, 2):
        t = heat("place 20 1", idle(rpm, f), run(1, 0.1, f, 20, 1, 0))[0]
        blown[rpm, f] = col(t, "fan")[-1]
        say(f"| {rpm} | {f} | {blown[rpm, f]:.2f} | {col(t, 'air')[-1]:.1f} | {3.5 * rpm / 3000 * (1, 1.5)[f - 1]:.2f} |")
t = heat("place 20 1", idle(1000, 0), run(1, 0.1, 0, 20, 1, 0))[0]
a, way = VALUES["fan_curve"], VALUES["air_way"]
n = VALUES["fan_ratio"][0] * 50
fan_pressure = 1.2 * (a[0] * n * n - a[1] * blown[3000, 1] ** 2)
push = 0.1 * 0.6 * (39 / 3.6) ** 2
say()
say(f"ファンを切ると、暖まった空気が上る分だけで 全部で {col(t, 'air')[-1]:.2f} kg/s。3,000 rpm・1 段のファンの圧は {fan_pressure:.0f} Pa。"
    f"39 km/h の車速の分は大きめに見て {push:.0f} Pa(流量で {push / fan_pressure * 50:.1f} %)なので省いた。")

say()
say("### 推定の影響(道路 約 30 km/h と最高速、外気 20 °C、ファン 1 段、調節器は全開。落ち着く水温の変わり方 °C)")
say()
say("| 変えたもの | 道路 約 30 km/h | 最高速 |")
say("|---|---|---|")


def tuned(name: str, change: dict) -> float:
    # without boiling, so that the difference can be seen
    t = heat("place 20 1", load(DRIVES[name, 1], 1), run(5400, 0.1, 1, 20, 1, 60), values=change | {"boil": [400.0, VALUES["boil"][1]]})[0]
    return float(col(t, "water")[-10:].mean())


scale = lambda name, k, i=0: {name: [x * (k if j == i or i < 0 else 1) for j, x in enumerate(VALUES[name])]}  # noqa: E731
changes = [("壁へ入る熱の割合 0.17 → 0.15", scale("metal", 0.15 / 0.17, 1)), ("同 0.17 → 0.20", scale("metal", 0.20 / 0.17, 1)), ("同 0.17 → 0.25", scale("metal", 0.25 / 0.17, 1)),
           ("合わせた係数 1.3 → 1.0", scale("core_air", 1 / 1.3)),
           ("放熱器の面(または熱伝達)-30 %", scale("core_air", 0.7)), ("同 +30 %", scale("core_air", 1.3)),
           ("ファンの圧 -30 %", scale("fan_curve", 0.7)), ("同 +30 %", scale("fan_curve", 1.3)),
           ("空気の道の抵抗 +50 %", scale("air_way", 1.5, -1)), ("燃料からの仕事の割合 +10 %", scale("fuel_work", 1.1, -1)),
           ("水の流量 -30 %", scale("water_flow", 0.7)), ("オイルクーラー -30 %", scale("oil_cooler", 0.7))]
names = ("道路 約 30 km/h", "最高速(平らな道、全開)")
with ThreadPoolExecutor(4) as pool:
    base = list(pool.map(lambda n: tuned(n, {}), names))
    rows = list(pool.map(lambda c: [tuned(n, c[1]) for n in names], changes))
say(f"| (元の値) | {base[0]:.0f} °C | {base[1]:.0f} °C |")
for (label, _), r in zip(changes, rows):
    say(f"| {label} | {r[0] - base[0]:+.0f} | {r[1] - base[1]:+.0f} |")

say()
say("### 目標との比較")
say()
t, kept = steady["道路 約 30 km/h", 1, 20]
w = col(kept, "water")[-360:]
want(79.5 <= w.min() and w.max() <= 85.5, f"外気 20 °C・ファン 1 段の道路の巡航を 80〜85 °C に保てる: {w.min():.1f}〜{w.max():.1f} °C(調節器は {col(kept, 'lever')[-1]:.2f}。全開なら {col(t, 'water')[-1]:.0f} °C)")
t = warming[0, 0]
five = np.interp(300, col(t, "t"), col(t, "water"))
want(40 <= five <= 70, f"暖機 5 分(ファン切・調節器 閉)で {five:.0f} °C。手引きは 5 分(D 656/21 18 頁)と 約 50 °C(D 656/23 45 頁)")
want(press[2000, 90] >= 3.5 and press[2000, 100] >= 3.5, f"油圧は 2,000 rpm で {press[2000, 90]:.1f}(油 90 °C)。手引きは 3.5 以上")
want(press[1200, 90] >= 3 and press[2500, 90] >= 6 and press[1200, 100] >= 3 and press[2500, 100] >= 5, f"Panther の最低の油圧を上回る: 1,200 rpm で {press[1200, 90]:.1f}、2,500 rpm で {press[2500, 90]:.1f}")
want(abs(drags[15] - 80) < 1 and drags[85] < 0.5, f"冷えた油の摩擦 15 °C で {drags[15]:.0f} N·m、暖まると {drags[85]:.0f}(始動の計算 260 - 180 = 80)")
for name in ("20° の坂、全開", "最高速(平らな道、全開)"):
    (once, steam, was), (later, _, _) = stops[name, 20, 0], stops[name, 20, 60]
    want(once - was > 10 and later - was < 0.6 * (once - was), f"{name}の直後に止めると {was:.0f} → {once:.0f} °C{'(沸く)' if steam else '(沸点 105 には届かない)'}、1,000 rpm で 1 分回してから止めると {later:.0f} °C まで")
road, field = "道路 約 30 km/h", "乾いた畑、全開"
use = [hour[n, 1] / mean(DRIVES[n, 1])[0] * 100 for n in (road, field)]
want(abs(use[0] / 450 - 1) < 0.25, f"燃料 道路: 100 km で {use[0]:.0f} L。手引きは約 450 L({use[0] / 4.5 - 100:+.0f} %)")
soft = hour["軟らかい土、全開", 1] / mean(DRIVES["軟らかい土、全開", 1])[0] * 100
want(use[1] < 780 < soft, f"燃料 荒れ地: 100 km で、平らな乾いた畑 {use[1]:.0f} L、軟らかい土 {soft:.0f} L。手引き(中くらいの荒れ地)の約 780 L は間に入る")
say()
say("すべて合格。" if not missed else f"不合格 {len(missed)} 件。")
if len(sys.argv) > 1:
    Path(sys.argv[1]).write_text("\n".join(lines) + "\n", encoding="utf-8")
sys.exit(1 if missed else 0)
