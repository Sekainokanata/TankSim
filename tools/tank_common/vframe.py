"""共通の車両座標 vehicle_frame.yaml を読む小さな道具(Python 3、PyYAML)。

    import sys; sys.path.insert(0, "/mnt/project-files/tank_common")   # PC では D:\\TankSim\\tools\\tank_common
    import vframe
    F = vframe.load()
    F.value("hull", "deck_z")            -> 1.78
    F.from_sound_legacy([-3.2, -0.26, 1.95])   -> [-3.2, 1.151, 1.95]
    F.muzzle_position(az_deg=30, el_deg=5)
    F.source("exhaust_L", az=0)          -> sources.json の hull_mm / 1000

座標は X 前・Y 左・Z 上、原点は第1転輪軸・車体中心線・地面(m)。詳しくは README.md。
"""
from __future__ import annotations

import ast
import json
import math
import os
import re
from typing import Sequence

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_PATH = os.path.join(HERE, "vehicle_frame.yaml")

# 旧「音のフォルダ」座標(左履帯中心 Y = 0)との差。yaml の legacy_frames.sound_left_track_m.y_shift と同じ。
SOUND_LEGACY_Y_SHIFT = 1.411


class Frame:
    def __init__(self, data: dict, path: str):
        self.data = data
        self.path = path
        self._sources = None

    # ---- 値の取り出し
    def entry(self, *keys):
        d = self.data
        for k in keys:
            d = d[k]
        return d

    def value(self, *keys):
        e = self.entry(*keys)
        return e["value"] if isinstance(e, dict) and "value" in e else e

    # ---- 旧座標から
    def from_sound_legacy(self, p: Sequence[float]) -> list[float]:
        shift = self.value("legacy_frames", "sound_left_track_m", "y_shift")
        return [float(p[0]), float(p[1]) + shift, float(p[2])]

    def to_sound_legacy(self, p: Sequence[float]) -> list[float]:
        shift = self.value("legacy_frames", "sound_left_track_m", "y_shift")
        return [float(p[0]), float(p[1]) - shift, float(p[2])]

    @staticmethod
    def from_hull_mm(p: Sequence[float]) -> list[float]:
        return [float(v) / 1000.0 for v in p]

    def from_running_gear_cad_mm(self, p: Sequence[float], side: str = "L") -> list[float]:
        y = (float(p[1]) / 1000.0) + self.value("legacy_frames", "running_gear_cad_mm", "y_shift")
        return [float(p[0]) / 1000.0, y if side == "L" else -y, float(p[2]) / 1000.0]

    @staticmethod
    def to_ue_cm(p: Sequence[float], actor_origin: Sequence[float] = (0.0, 0.0, 0.0)) -> list[float]:
        x, y, z = (float(p[i]) - float(actor_origin[i]) for i in range(3))
        return [100.0 * x, -100.0 * y, 100.0 * z]

    # ---- 砲塔と砲
    def turret_to_vehicle(self, uvw: Sequence[float], az_deg: float) -> list[float]:
        a = math.radians(az_deg)
        ax, ay = self.value("turret", "axis_x"), self.value("turret", "axis_y")
        u, v, w = (float(c) for c in uvw)
        return [ax + math.cos(a) * u - math.sin(a) * v, ay + math.sin(a) * u + math.cos(a) * v, w]

    def muzzle_position(self, az_deg: float = 0.0, el_deg: float = 0.0, point: str = "muzzle_brake_center") -> list[float]:
        """砲口(既定は制退器の中央)の位置。砲耳を中心に俯仰、旋回軸を中心に旋回。"""
        tr = self.value("gun", "trunnion")
        pt = self.value("gun", point)
        ax = self.value("turret", "axis_x")
        L = pt[0] - tr[0]                      # 砲耳から点までの距離(俯仰 0 で X 方向)
        e = math.radians(el_deg)
        u = (tr[0] - ax) + L * math.cos(e)     # 砲塔座標(旋回軸から前へ)
        w = tr[2] + L * math.sin(e)
        return self.turret_to_vehicle([u, pt[1] - tr[1], w], az_deg)

    def gun_direction(self, az_deg: float = 0.0, el_deg: float = 0.0) -> list[float]:
        a, e = math.radians(az_deg), math.radians(el_deg)
        return [math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)]

    # ---- 音源(tank_hull_model/out/sources.json)
    def sources(self) -> dict:
        if self._sources is None:
            ref = self.data["sources_ref"]["file"]
            path = os.path.normpath(os.path.join(os.path.dirname(self.path), ref))
            with open(path, encoding="utf-8") as f:
                self._sources = json.load(f)
        return self._sources

    def source(self, name: str, az: int = 0) -> list[float]:
        t = self.sources()["turret"][str(az)]
        rec = t["sources"].get(name) or t["crew_ears"][name]
        return self.from_hull_mm(rec["hull_mm"])


# ---- 駆動系の部品(2026-12-17 追加)
def _drivetrain(self, name: str) -> list[float]:
    """駆動系の部品の位置(共通座標、m)。vehicle_frame.yaml の drivetrain 節。"""
    return [float(v) for v in self.value("drivetrain", name)]


def _drivetrain_positions(self) -> dict:
    return {k: _drivetrain(self, k) for k in self.data["drivetrain"]}


Frame.drivetrain = _drivetrain
Frame.drivetrain_positions = _drivetrain_positions


# ---- 式(expr)の計算と照合(2026-12-18 追加、本拠レビュー v4)
# yaml の項目は value と並べて expr(value 全体)、expr_x / expr_y / expr_z(点の 1 成分。点の並びなら各点のその成分)、
# uvw_expr(uvw 全体)を持てる。式に書けるのは数、+ - * /、[ ]、"節.名前"(その項目の value)、添字 [i]、
# 関数 sin cos tan radians degrees sqrt。attach: turret の項目は value = 砲塔 0° の turret_to_vehicle(uvw) も確かめる。
_FUNCS = {"sin": math.sin, "cos": math.cos, "tan": math.tan, "radians": math.radians,
          "degrees": math.degrees, "sqrt": math.sqrt}
_AXIS = {"x": 0, "y": 1, "z": 2}


def _eval_node(self, n):
    if isinstance(n, ast.Expression):
        return _eval_node(self, n.body)
    if isinstance(n, ast.Constant) and isinstance(n.value, (int, float)):
        return float(n.value)
    if isinstance(n, ast.UnaryOp) and isinstance(n.op, (ast.USub, ast.UAdd)):
        v = _eval_node(self, n.operand)
        return -v if isinstance(n.op, ast.USub) else v
    if isinstance(n, ast.BinOp) and isinstance(n.op, (ast.Add, ast.Sub, ast.Mult, ast.Div)):
        a, b = _eval_node(self, n.left), _eval_node(self, n.right)
        if isinstance(n.op, ast.Add):
            return a + b
        if isinstance(n.op, ast.Sub):
            return a - b
        return a * b if isinstance(n.op, ast.Mult) else a / b
    if isinstance(n, ast.List):
        return [_eval_node(self, e) for e in n.elts]
    if isinstance(n, ast.Subscript):
        base = _eval_node(self, n.value)
        idx = int(_eval_node(self, n.slice))
        return base[idx]
    if isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and n.func.id in _FUNCS and not n.keywords:
        return _FUNCS[n.func.id](*[_eval_node(self, a) for a in n.args])
    if isinstance(n, ast.Attribute):
        keys = []
        m = n
        while isinstance(m, ast.Attribute):
            keys.append(m.attr)
            m = m.value
        if isinstance(m, ast.Name):
            keys.append(m.id)
            v = self.value(*reversed(keys))
            return [float(x) if not isinstance(x, list) else x for x in v] if isinstance(v, list) else float(v)
    raise ValueError(f"vehicle_frame の式に使えない書き方: {ast.dump(n)}")


def _eval_expr(self, text: str):
    """vehicle_frame の式を計算する(例: "hull.upper_half_width - armor.upper_side")。"""
    return _eval_node(self, ast.parse(text, mode="eval"))


def _close(a, b, tol):
    if isinstance(a, list) or isinstance(b, list):
        return isinstance(a, list) and isinstance(b, list) and len(a) == len(b) and all(_close(x, y, tol) for x, y in zip(a, b))
    return a is not None and b is not None and abs(float(a) - float(b)) <= tol


def _check(self, tol: float = 5e-4) -> list:
    """式を持つ項目を全部計算して value と比べる。合わないものを (場所, 式の値, value) で返す(空なら全部一致)。
    tol は 0.5 mm(value は mm か 0.1 mm で丸めて書いている)。"""
    bad, n = [], 0

    def walk(d, path):
        nonlocal n
        if not isinstance(d, dict):
            return
        if "value" in d:
            v = d["value"]
            for k, ex in d.items():
                if not (isinstance(k, str) and k.endswith("expr") or k.startswith("expr_")):
                    continue
                n += 1
                got = _eval_expr(self, ex)
                if k == "expr":
                    want = v
                elif k == "uvw_expr":
                    want = d.get("uvw")
                else:
                    ax = k.split("_", 1)[1]
                    if isinstance(v, dict):
                        want = v.get(ax)
                    elif v and isinstance(v[0], list):
                        want = [p[_AXIS[ax]] for p in v]
                        got = [got] * len(v)
                    else:
                        want = v[_AXIS[ax]]
                if not _close(got, want, tol):
                    bad.append((".".join(path) + ":" + k, got, want))
            if d.get("attach") == "turret" and "uvw" in d:
                n += 1
                got = self.turret_to_vehicle(d["uvw"], 0.0)
                if not _close(got, v, tol):
                    bad.append((".".join(path) + ":attach turret", got, v))
            return
        for k, e in d.items():
            walk(e, path + [str(k)])

    walk(self.data, [])
    self._n_checked = n
    return bad


def _point(self, section: str, name: str, az_deg: float = 0.0) -> list[float]:
    """車内の点・ハッチの位置(共通座標)。attach: turret なら砲塔の旋回 az に付いて回す。"""
    e = self.entry(section, name)
    if e.get("attach") == "turret":
        return self.turret_to_vehicle(e["uvw"], az_deg)
    return [float(c) for c in e["value"]]


def _hatch_normal(self, name: str, az_deg: float = 0.0) -> list[float]:
    e = self.entry("hatches", name)
    nx, ny, nz = (float(c) for c in e["normal"])
    if e.get("attach") == "turret":
        a = math.radians(az_deg)
        nx, ny = math.cos(a) * nx - math.sin(a) * ny, math.sin(a) * nx + math.cos(a) * ny
    return [nx, ny, nz]


def _targets(self) -> dict:
    """式か uvw を持つ項目の、式から計算し直した value(と uvw)。{(節, 項目): {"value": …, "uvw": …}}"""
    out = {}
    for sec, items in self.data.items():
        if not isinstance(items, dict):
            continue
        for name, e in items.items():
            if not (isinstance(e, dict) and "value" in e):
                continue
            new = {}
            if "uvw_expr" in e:
                new["uvw"] = _eval_expr(self, e["uvw_expr"])
            if "expr" in e:
                new["value"] = _eval_expr(self, e["expr"])
            elif e.get("attach") == "turret" and "uvw" in e:
                new["value"] = self.turret_to_vehicle(new.get("uvw", e["uvw"]), 0.0)
            else:
                v = json.loads(json.dumps(e["value"]))
                for ax, i in _AXIS.items():
                    if f"expr_{ax}" not in e:
                        continue
                    got = _eval_expr(self, e[f"expr_{ax}"])
                    if isinstance(v, dict):
                        v[ax] = got
                    elif isinstance(v[0], list):
                        for q in v:
                            q[i] = got
                    else:
                        v[i] = got
                    new["value"] = v
            if new:
                out[(sec, name)] = new
    return out


def _fmt(v) -> str:
    if isinstance(v, dict):
        return "{" + ", ".join(f"{k}: {_fmt(x)}" for k, x in v.items()) + "}"
    if isinstance(v, list):
        return "[" + ", ".join(_fmt(x) for x in v) + "]"
    r = round(float(v), 4) + 0.0
    return f"{r:.3f}" if abs(r - round(r, 3)) < 1e-9 else f"{r:.4f}"


def _span(line: str, key: str):
    """1 行の中の「key: 値」の値の範囲(かっこの対応を数える)。"""
    m = re.search(r"[{,]\s*" + key + r":\s*", line)
    if not m:
        return None
    i = j = m.end()
    depth = 0
    while j < len(line):
        c = line[j]
        if c in "[{":
            depth += 1
        elif c in "]}":
            if depth == 0:
                break
            depth -= 1
        elif c == "," and depth == 0:
            break
        j += 1
    return i, j


def update(path: str | None = None) -> list:
    """式と uvw から value を計算し直して yaml に書き戻す(基準の値を変えたあとに使う)。変えた項目を返す。"""
    path = path or os.environ.get("TANK_VEHICLE_FRAME", DEFAULT_PATH)
    changed = []
    for _ in range(6):                                  # 式が式の値を読むので、変わらなくなるまで繰り返す
        F = load(path)
        targets = _targets(F)
        with open(path, encoding="utf-8", newline="") as f:
            lines = f.read().split("\n")
        sec, n = None, 0
        for li, line in enumerate(lines):
            m = re.match(r"([A-Za-z_0-9]+):", line)
            if m:
                sec = m.group(1)
            m = re.match(r"  ([A-Za-z_0-9]+):\s*\{", line)
            new = targets.get((sec, m.group(1))) if m else None
            for key, v in (new or {}).items():
                old = F.entry(sec, m.group(1))[key]
                a, b = _span(lines[li], key)
                if isinstance(old, dict):
                    same = all(_close(old[k], v[k], 5e-5) for k in old)
                else:
                    same = _close(old, v, 5e-5)
                if not same:
                    lines[li] = lines[li][:a] + _fmt(v) + lines[li][b:]
                    changed.append((f"{sec}.{m.group(1)}.{key}", old, v))
                    n += 1
        if not n:
            break
        with open(path, "w", encoding="utf-8", newline="") as f:
            f.write("\n".join(lines))
    return changed


Frame.eval_expr = _eval_expr
Frame.check = _check
Frame.point = _point
Frame.hatch_normal = _hatch_normal


def load(path: str | None = None) -> Frame:
    path = path or os.environ.get("TANK_VEHICLE_FRAME", DEFAULT_PATH)
    with open(path, encoding="utf-8") as f:
        return Frame(yaml.safe_load(f), path)


if __name__ == "__main__":
    import sys
    if "--update" in sys.argv:
        for name, old, new in update():
            print("  書き直し", name, old, "->", _fmt(new))
    F = load()
    print("deck_z", F.value("hull", "deck_z"))
    print("muzzle az0 el0", F.muzzle_position())
    print("sources.json muzzle", F.source("muzzle"))
    print("muzzle az90", F.muzzle_position(90), "sources.json", F.source("muzzle", 90))
    print("legacy fan", F.from_sound_legacy([-3.2, -0.26, 1.95]), "sources.json", F.source("fan_L_front"))
    print("drivetrain hull_front", F.drivetrain("hull_front"), "sources.json", F.source("transmission_front"))
    print("drivetrain", F.drivetrain_positions())
    bad = F.check()
    print(f"expr check: {F._n_checked} 個を照合、合わないもの {len(bad)}")
    for b in bad:
        print("  NG", b)
    print("inner upper/lower", F.value("hull_inner", "upper_half_width"), F.value("hull_inner", "lower_half_width"))
    print("commander hatch az0/az90", F.point("hatches", "commander"), F.point("hatches", "commander", 90))
    raise SystemExit(1 if bad else 0)
