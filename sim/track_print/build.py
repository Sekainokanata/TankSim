"""The print of the Tiger's track in the ground: pictures of height for the material, and the soil beside the rut.

    cmake -S sim/track_print -B sim/out/track_print && cmake --build sim/out/track_print --config Release
    python sim/track_print/build.py <folder with the programs>              everything (about 4 minutes on 4 cores), into data/
    python sim/track_print/build.py <folder with the programs> --section    only the cross-section of the soil, again (data/press.json)

numpy and PyYAML are enough. How it works and what is estimated: docs/duet_report_2026-12-31_履板の跡.md
"""
from __future__ import annotations

import csv
import json
import os
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

import soles

HERE = Path(__file__).resolve().parent
DATA = HERE / "data"
V = soles.PRINT
S, G = V["soil"], V["grid"]
KINDS = ("hard", "field", "soft")
WIDTH = soles.T["width"]
NX, NY, ACROSS = int(G["cells_pitch"]), int(G["cells_across"]), float(G["width_across"])
DX, DY = soles.T["pitch"] / NX, ACROSS / NY
X, Y = soles.axes(NX, NY, ACROSS)
J0, J1 = (int(v) for v in np.searchsorted(Y, [-WIDTH / 2, WIDTH / 2]))
SETS = {"cad": lambda: soles.cad(X, Y), "drawing_left": lambda: soles.drawing(X, Y, True), "drawing_right": lambda: soles.drawing(X, Y, False)}


def ceiling(sole: np.ndarray) -> np.ndarray:
    """How high soil can rise: in a hole of the sole no higher than about the width of the hole, over the steel beside it."""
    out = sole.copy()
    grow = S["hole_rise"] * np.array([DX, DY])
    inside = slice(J0, J1)
    s = np.where(sole >= soles.OPEN, np.inf, sole)[:, inside]
    for _ in range(40):
        near = np.minimum(np.minimum(np.roll(s, 1, 0), np.roll(s, -1, 0)) + grow[0],
                          np.minimum(np.c_[s[:, :1], s[:, :-1]], np.c_[s[:, 1:], s[:, -1:]]) + grow[1])
        s = np.where(sole[:, inside] >= soles.OPEN, np.minimum(s, near), s)
    out[:, inside] = np.minimum(s, soles.OPEN)
    return out


PIN_UP = {"cad": soles.T["pin_diameter"] / 2 + 16 + soles.T["grouser_height"], "drawing_left": V["drawing"]["pin_up"], "drawing_right": V["drawing"]["pin_up"]}


def bekker(kind: int, depth: float) -> float:
    """Pressure (Pa) that presses the track so deep (m), with the numbers of the driving model."""
    g = soles.values("drive.yaml")["ground"]
    return (float(g["kc"][kind]) / (WIDTH / 1000) + float(g["kphi"][kind])) * depth ** float(g["exponent"][kind])


# ------------------------------------------------------------ cross-section ----

def section(folder: Path) -> dict:
    """press.cpp for each depth of the two soils that yield: pressure, part squeezed out, profile beside the track."""
    size = {("field", 0): (0.0145, 2.4, 1.0, 2), ("field", 1): (0.0161, 2.4, 1.0, 7), ("field", 2): (0.0181, 2.8, 1.2, 10),
            ("soft", 0): (0.0181, 4.2, 1.2, 8), ("soft", 1): (0.0181, 4.2, 1.2, 8), ("soft", 2): (0.0242, 5.0, 1.4, 10)}

    def one(key):
        name, k = key
        kind = KINDS.index(name)
        dx, long, high, more = size[key]
        depth = V["cases"][f"depth_{name}"][k]
        rho = S["weight"] / 9.81
        dry = rho / (1 + S["water"][kind])
        air = 1 - dry / S["grain_density"] - dry * S["water"][kind] / 1000
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / "out.csv"
            args = [WIDTH / 1000, (depth + more) / 1000, rho, S["young"][kind], S["poisson"], S["cohesion"][kind], S["friction"][kind],
                    S["packed_before"][kind], S["packing"][kind], air, dx, 1.0, long, high]
            subprocess.run([str(folder / "press"), *map(str, args), str(out)], check=True, capture_output=True)
            rows = list(csv.reader(out.open()))[1:]
        get = lambda n: np.array([[float(a), float(b)] for r, a, b in rows if r == n])        # noqa: E731
        load, top = get("load"), get("surface")
        half = WIDTH / 2000
        beside = top[top[:, 0] > half + dx]
        rut = -np.minimum(top[:, 1], 0).sum() * dx
        up = np.maximum(beside[:, 1], 0)
        away = np.arange(0, 2400, 20.0)                       # mm from the edge
        shape = np.interp(away, (beside[:, 0] - half) * 1000, up, right=0.0)
        return {"soil": name, "depth_mm": depth, "air": round(air, 3), "pressure_kPa": round(float(np.interp(depth / 1000, load[:, 0], load[:, 1])) / 1000, 1),
                "bekker_kPa": round(bekker(kind, depth / 1000) / 1000, 1), "squeezed_out": round(float(up.sum() * dx / rut), 3),
                "rise_mm": round(float(up.max()) * 1000, 1), "away_mm": away.tolist(), "shape_per_mm": (shape / (shape.sum() * 20.0)).round(8).tolist()}

    with ThreadPoolExecutor(os.cpu_count()) as pool:
        return {f"{r['soil']}_{r['depth_mm']}": r for r in pool.map(one, size)}


def beside(area: float, kind: int, shape: dict, away: np.ndarray) -> np.ndarray:
    """Height (mm) of the soil at a distance from the edge, for an area squeezed out on this side (mm2)."""
    share = S["lip_share"]
    wide = np.interp(away, shape["away_mm"], shape["shape_per_mm"], right=0.0) * area * (1 - share)
    slope = np.tan(np.radians(S["stands_loose"][kind]))
    top = np.sqrt(2 * share * area * slope)                    # a heap with a steep side to the rut
    return np.where(away >= 0, wide + np.maximum(top - away * slope, 0), 0.0)


# ------------------------------------------------------------------ prints ----

def tip_depth(sole: np.ndarray, depth: float, n: float) -> float:
    """How deep the tips go when the link carries what a flat plate carries at this depth: mean((z - s)^n) = depth^n."""
    s = sole[:, J0:J1]
    lo, hi = depth, depth + 120
    for _ in range(60):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if (np.maximum(mid - s, 0) ** n).mean() < depth ** n else (lo, mid)
    return hi


def call(program: Path, what: str, head: list, arrays: list) -> np.ndarray:
    with tempfile.TemporaryDirectory() as tmp:
        a, b = Path(tmp) / "in", Path(tmp) / "out"
        a.write_bytes(np.array(head, "<f8").tobytes() + b"".join(np.asarray(v, "<f8").tobytes() for v in arrays))
        subprocess.run([str(program), what, str(a), str(b)], check=True)
        return np.frombuffer(b.read_bytes(), "<f8")


def loosen(ground: np.ndarray, sole: np.ndarray, deep: float, slip: float) -> np.ndarray:
    """Soil between the grousers while the track slips: the links pass over (1 - slip) of a pitch of ground per pitch,
    so a part of the room stays empty, on the side from which the grousers come (their front)."""
    out = ground.copy()
    for j in range(J0, J1):
        low = sole[:, j].min()
        if low >= soles.OPEN:
            continue
        layer = np.maximum(ground[:, j] + deep - low, 0)
        bar = sole[:, j] < low + 3
        if bar.all() or not bar.any():
            continue
        starts = [i for i in range(NX) if not bar[i] and bar[i - 1]]             # just in front of a grouser
        for i in starts:
            gap = []
            while not bar[i % NX]:
                gap.append(i % NX)
                i += 1
            take = slip * layer[gap].sum()
            for c in gap:
                t = min(take, layer[c])
                layer[c] -= t
                take -= t
        out[:, j] = np.where(layer > 0, layer - deep + low, np.minimum(ground[:, j], low - deep))
    return out


def one_print(program: Path, sole: np.ndarray, pin_up: float, kind: int, depth: float, slip: float, shape: dict,
              before: np.ndarray | None = None, tips: float | None = None) -> dict:
    firm, loose = np.tan(np.radians(S["stands_firm"][kind])), np.tan(np.radians(S["stands_loose"][kind]))
    deep = tip_depth(sole, depth, S["exponent"][kind]) if tips is None else tips
    start = np.zeros((NX, NY)) if before is None else before
    r = call(program, "press", [NX, NY, DX, DY, deep, S["flows_round"][kind], max(1.0, deep / 40), J0, J1], [ceiling(sole), start])
    ground, down = r[:NX * NY].reshape(NX, NY), r[NX * NY:].reshape(NX, NY)
    out = down.sum() * DX * DY / (NX * DX) * shape["squeezed_out"]       # mm2 = mm3 per mm of way
    side = np.array([out / 2, out / 2])                         # at the inner and the outer edge
    outside = start.mean(0)
    outside = outside + beside(side[0], kind, shape, -WIDTH / 2 - Y) + beside(side[1], kind, shape, Y - WIDTH / 2)
    under = loosen(ground, ceiling(sole), deep, slip) if slip > 0 else ground
    broken = np.full((NX, NY), 1.0 if slip > 0 else 0.0)
    q = call(program, "leave", [NX, NY, DX, DY, deep, slip, firm, loose, S["swell"][kind], J0, J1,
                                soles.GEAR["road_wheel"]["diameter"] / 2 + 30, np.radians(V["roll_off"]["climb"]), pin_up], [sole, under, broken, outside])
    n = int(q[0])
    three = q[3:].reshape(3 * n, NY)
    h = three[n:2 * n]
    return {"height": h, "deep": deep, "side": side, "packed": down.sum() * DX * DY / (NX * DX) - out,
            "rut": -(ground[:, J0:J1] - start[:, J0:J1]).sum() * DX * DY / (NX * DX), "left": h[:, J0:J1].mean() * WIDTH - ground[:, J0:J1].mean() * WIDTH, "lost": q[1] / (n * DX),
            "repeat": float(np.abs(three[n:2 * n] - three[2 * n:]).mean()), "raw_print": n}


def resample(h: np.ndarray, count: int) -> np.ndarray:
    """One print to another number of points along the track; it repeats without a seam."""
    n = len(h)
    at = (np.arange(count) + 0.5) * n / count - 0.5
    i = np.floor(at).astype(int)
    f = (at - i)[:, None]
    return h[i % n] * (1 - f) + h[(i + 1) % n] * f


def encode(h: np.ndarray) -> np.ndarray:
    v = np.round(h / G["raw_step"]) + 32768
    assert v.min() >= 0 and v.max() <= 65535
    return v.astype("<u2")


def main() -> None:
    folder = Path(sys.argv[1]).resolve()
    DATA.mkdir(exist_ok=True)
    book = DATA / "press.json"
    if "--section" in sys.argv or not book.exists():
        book.write_text(json.dumps(section(folder), ensure_ascii=False, indent=0), encoding="utf-8")
        for k, r in json.loads(book.read_text(encoding="utf-8")).items():
            print(k, r["pressure_kPa"], "kPa, Bekker", r["bekker_kPa"], "squeezed out", r["squeezed_out"], "rises", r["rise_mm"], "mm")
        if "--section" in sys.argv:
            return
    shapes = json.loads(book.read_text(encoding="utf-8"))
    jobs = []
    for name, make in SETS.items():
        (DATA / name).mkdir(exist_ok=True)
        sole = make()
        for kind, soil in enumerate(KINDS):
            for depth in V["cases"][f"depth_{soil}"]:
                shape = shapes.get(f"{soil}_{depth}") or shapes["field_20"] | {"squeezed_out": S["squeezed_hard"]}
                jobs += [(name, sole, kind, soil, depth, slip, shape) for slip in V["cases"]["slip"]]

    def one(job):
        name, sole, kind, soil, depth, slip, shape = job
        r = one_print(folder / "print", sole, PIN_UP[name], kind, depth, slip, shape)
        h = resample(r["height"], int(G["cells_out"]))
        file = f"{name}/{soil}_d{depth:03d}_s{round(100 * slip):02d}.r16"
        encode(h.T[::-1]).tofile(DATA / file)                   # rows: from the outer side to the hull; columns: forward
        away = np.arange(0, 2401, 50.0)
        rise = [beside(r["side"][k], kind, shape, away) for k in (1, 0)]
        inner = h[:, J0 + 40:J1 - 40]
        far = [float(np.interp(0.1 * v.max(), v[::-1], away[::-1])) for v in rise]
        line = {"file": file, "sole": name, "soil": soil, "soil_index": kind, "depth_mm": depth, "slip": slip, "period_mm": round(130 * (1 - slip), 3),
                "tip_depth_mm": round(r["deep"], 2), "mean_height_mm": round(float(h[:, J0:J1].mean()), 2),
                "relief_mm": round(float(np.percentile(inner, 98) - np.percentile(inner, 2)), 1), "relief_rms_mm": round(float((inner - inner.mean(0)).std()), 2),
                "lip_mm": [round(float(h[:, v].mean(0).max()), 1) for v in (slice(J1, NY), slice(0, J0))], "beside_outer_mm": rise[0].round(2).tolist(), "beside_inner_mm": rise[1].round(2).tolist(),
                "tenth_at_mm": [round(v) for v in far],
                "area_mm2": {"rut": round(r["rut"], 1), "packed": round(r["packed"], 1), "outer": round(r["side"][1], 1), "inner": round(r["side"][0], 1),
                             "back_in": round(r["left"], 1), "no_room": round(r["lost"], 1)},
                "repeat_error_mm": round(r["repeat"], 3)}
        print(file, {k: line[k] for k in ("tip_depth_mm", "relief_mm", "lip_mm", "repeat_error_mm")}, line["area_mm2"], flush=True)
        return line

    def again(job):
        """The same rut a second time, the links set down a part of a pitch further on: what is left of the first print."""
        name, kind, offset = job
        soil, sole = KINDS[kind], SETS[name]()
        depth = V["cases"][f"depth_{soil}"][1]
        shape = shapes.get(f"{soil}_{depth}") or shapes["field_20"] | {"squeezed_out": S["squeezed_hard"]}
        first = one_print(folder / "print", sole, PIN_UP[name], kind, depth, 0.0, shape)["height"]
        moved = np.roll(first, round(offset * NX), 0)
        both = one_print(folder / "print", sole, PIN_UP[name], kind, depth, 0.0, shape, before=moved)
        h, inner = both["height"], slice(J0 + 40, J1 - 40)
        flat = lambda v: (v[:, inner] - v[:, inner].mean(0)).ravel()                       # noqa: E731
        a = np.column_stack([flat(first), flat(moved)])
        part = np.linalg.lstsq(a, flat(h), rcond=None)[0] if offset else (None, None)       # the same place: one cannot tell them apart
        file = None
        if offset == 0.5 and name == "cad":
            (DATA / "second").mkdir(exist_ok=True)
            file = f"second/{name}_{soil}_d{depth:03d}_half.r16"
            encode(resample(h, int(G["cells_out"])).T[::-1]).tofile(DATA / file)
        line = {"sole": name, "soil": soil, "depth_mm": depth, "offset_pitch": offset, "new_print": part[0] and round(float(part[0]), 2),
                "old_print": part[1] and round(float(part[1]), 2), "difference_rms_mm": round(float((h[:, inner] - first[:, inner]).std()), 2),
                "relief_rms_mm": round(float(flat(first).std()), 2), "mean_height_mm": [round(float(v[:, J0:J1].mean()), 2) for v in (first, h)],
                "beside_more_mm2": round(float(both["side"].sum()), 1), "file": file}
        print(line, flush=True)
        return line

    twice = [(n, k, o) for n in ("cad", "drawing_left") for k in range(3) for o in (0.0, 0.25, 0.5)]
    with ThreadPoolExecutor(os.cpu_count()) as pool:
        lines = list(pool.map(one, jobs))
        seconds = list(pool.map(again, twice))
    head = {"format": "16 bit unsigned, little endian; height in mm over the old ground = (value - 32768) * 0.01",
            "width": int(G["cells_out"]), "height": NY, "columns": "along the track, forward; the picture is one print long (period_mm) and repeats",
            "rows": "across, 1040 mm, from the outer side (0) to the hull (511); row = (520 - y_out) / 2.03125 with y_out in mm from the middle of the track, + = away from the hull",
            "beside_mm": np.arange(0, 2401, 50).tolist(), "prints": lines, "second_time": seconds}
    (DATA / "prints.json").write_text(json.dumps(head, ensure_ascii=False, indent=1), encoding="utf-8")


if __name__ == "__main__":
    main()
