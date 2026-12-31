"""The soil that the Tiger's track pushes aside in a turn: runs side.cpp for each soil and depth.

    cmake -S sim/track_side -B sim/out/track_side && cmake --build sim/out/track_side --config Release
    python sim/track_side/build.py <folder with the program>              the six cases of the table, into data/side.json (about 45 minutes on 4 cores)
    python sim/track_side/build.py <folder with the program> --tests      the same with other values and grids, into data/tests.json (about 40 minutes)
    python sim/track_side/build.py <folder with the program> --tests --only=<part of a name>     only run these, then --tests --read
    python sim/track_side/build.py <folder with the program> --read       only read the results of the program again

What the program writes stays in <folder with the program>/runs. numpy and PyYAML are enough.
How it works and what is estimated: docs/duet_report_2026-12-31_曲がるときの土.md
"""
from __future__ import annotations

import json
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
DATA = HERE / "data"


def values(name: str) -> dict:
    """{group: {name: value}} of a file of cad/params."""
    book = yaml.safe_load((ROOT / "cad/params" / name).read_text(encoding="utf-8"))
    return {g: {k: v["value"] for k, v in rows.items() if isinstance(v, dict) and "value" in v} for g, rows in book.items() if isinstance(rows, dict)}


P, OLD, DRIVE = values("track_side.yaml"), values("track_print.yaml"), values("drive.yaml")
SOILS = ("field", "soft")
WIDTH = 0.725                                       # m, as in the request; checked against the CAD values in check.py
WAYS = P["cases"]["ways"]
# of sim/track_print/build.py section(): its cell, half length and depth of the piece of ground (m), and what the soil comes back (mm)
PRESS = {("field", 0): (0.0145, 2.4, 1.0, 2), ("field", 1): (0.0161, 2.4, 1.0, 7), ("field", 2): (0.0181, 2.8, 1.2, 10),
         ("soft", 0): (0.0181, 4.2, 1.2, 8), ("soft", 1): (0.0181, 4.2, 1.2, 8), ("soft", 2): (0.0242, 5.0, 1.4, 10)}


def inputs(soil: str, k: int) -> dict:
    """What side.cpp needs for a soil and its k-th depth."""
    kind, s = SOILS.index(soil), OLD["soil"]
    n = kind + 1                                    # track_print.yaml has the hard ground first
    rho = s["weight"] / 9.81
    dry = rho / (1 + s["water"][n])
    _, long, high, more = PRESS[soil, k]
    return {"width": WIDTH, "depth": (OLD["cases"][f"depth_{soil}"][k] + more) / 1000, "density": rho, "young": s["young"][n], "poisson": s["poisson"],
            "cohesion": s["cohesion"][n], "friction": s["friction"][n], "packed_before": s["packed_before"][n], "packing": s["packing"][n],
            "air": 1 - dry / s["grain_density"] - dry * s["water"][n] / 1000, "swell": s["swell"][n], "swells": P["soil"]["swells"],
            "dx": P["grid"][f"cell_{soil}"][k], "long": long, "high": high, "more": max(WAYS), "still": P["grid"]["still"], "still_deep": P["grid"][f"still_deep_{soil}"][k],
            "cohesion_left": P["soil"]["cohesion_left"], "shear_to_loose": P["soil"]["shear_to_loose"], "rub_sole": P["track"]["rub_sole"], "rub_side": P["track"]["rub_side"],
            "wall": P["track"]["wall"], "side_speed": P["track"]["side_speed"], "settle": P["grid"]["settle"], "courant": P["grid"]["courant"], "ways": [w for w in WAYS if w > 0]}


def run(folder: Path, name: str, v: dict, threads: int = 4, only_read: bool = False) -> dict:
    """Run the program, or read what it wrote: {"cases": {(motion, way): {...}}, "x": m from the middle, ...}"""
    runs = folder / "runs"
    runs.mkdir(exist_ok=True)
    given, out = runs / f"{name}.values", runs / f"{name}.txt"
    text = "".join(f"{k} {' '.join(map(str, x)) if isinstance(x, list) else x}\n" for k, x in v.items())
    if not only_read and not (out.exists() and given.exists() and given.read_text() == text and out.stat().st_mtime > max(program(folder).stat().st_mtime, given.stat().st_mtime)):
        given.write_text(text)
        subprocess.run([str(program(folder)), str(given), str(out), str(threads)], check=True)
    r, case = {"cases": {}}, None
    for line in out.read_text().splitlines():
        w = line.split()
        if w[0] == "grid":
            start, step = float(w[1]), float(w[2])
        elif w[0] == "pressed":
            r["pressure"] = float(w[1]) / v["width"]
        elif w[0] == "case":
            n = [float(t) for t in w[1:]]
            case = r["cases"][int(n[0]), n[1]] = dict(zip(("down", "ahead", "sole", "closer", "again_depth", "depth"), n[2:]))
        elif w[0] in ("fill", "top", "again") and len(w) > 1:
            case[w[0]] = np.array(w[1:], float)
    r["x"] = start + step * np.arange(len(case["fill"]))
    r["step"] = step
    return r


def program(folder: Path) -> Path:
    for p in (folder / "side", folder / "side.exe", folder / "Release/side.exe"):
        if p.exists():
            return p
    raise SystemExit(f"no program side in {folder}")


def edge(x: np.ndarray, h: np.ndarray, side: int, depth: float, way: float) -> float:
    """Where the rut ends (m from the middle of the first place, outwards): half way up its wall, coming from outside."""
    s = 1 if side == 0 else -1
    out = np.arange(0.0, WIDTH / 2 + (way if side == 0 else 0) + 0.5, 0.001)
    inside = np.nonzero(np.interp(s * out, x, h) < -depth / 2)[0]
    return float(out[inside[-1]] if len(inside) else WIDTH / 2)


def beside(x: np.ndarray, h: np.ndarray, side: int, start: float, away: np.ndarray) -> np.ndarray:
    return np.interp((1 if side == 0 else -1) * (start + away), x, h)


def summary(r: dict, depth: float) -> dict:
    """From the profiles: the table (difference to a way of 0) and what became of the soil."""
    away = np.arange(0, P["cases"]["distance_most"] + 1e-9, P["cases"]["distance_step"])
    fine = np.arange(0, 2.0, 0.005) + 0.0025
    x, still = r["x"], r["cases"][0, 0.0]["fill"]
    zero = [edge(x, still, s, depth, 0) for s in (0, 1)]
    rows = {}
    for (motion, way), c in r["cases"].items():
        h = c["fill"]
        e = [edge(x, h, s, depth, way) for s in (0, 1)]
        heap = [beside(x, h, s, e[s], fine) - beside(x, still, s, zero[s], fine) for s in (0, 1)]
        row = {"edge_m": [round(v, 4) for v in e], "wider_m": [round(e[s] - zero[s], 4) for s in (0, 1)],
               "height_m": [(beside(x, h, s, e[s], away) - beside(x, still, s, zero[s], away)).round(5).tolist() for s in (0, 1)],
               "top_m": [round(float(np.convolve(beside(x, h, s, e[s], fine), np.ones(10) / 10, "valid").max()), 4) for s in (0, 1)],      # mean of 5 cm: not one clod
               "heap_m2": [round(float(v.sum() * 0.005), 5) for v in heap],
               "ahead_N": c["ahead"], "sole_N": c["sole"], "down_N": c["down"], "depth_end_m": c["depth"]}
        if way > 0:
            moved = depth * way
            rut = lambda v: -np.minimum(v, 0).sum() * r["step"]                                # noqa: E731
            up = lambda v: np.maximum(v, 0).sum() * r["step"]                                  # noqa: E731
            row["moved_m2"] = round(moved, 5)
            row["rut_more_m2"], row["up_more_m2"] = round(float(rut(h) - rut(still)), 5), round(float(up(h) - up(still)), 5)
            row["closer_more_m2"] = round(c["closer"] - r["cases"][0, 0.0]["closer"], 5)
            row["slope_deg"] = slopes(x, h, 0, e[0])
            if "again" in c:
                row["again"] = trodden(x, h, c, way, r["step"])
        rows[f"{motion}_{way:g}"] = row
    return {"edge_zero_m": [round(v, 4) for v in zero], "pressure_kPa": round(r["pressure"] / 1000, 1), "cases": rows}


def trodden(x: np.ndarray, h: np.ndarray, c: dict, way: float, step: float) -> dict:
    """A second track over the heap, with the load that pressed the rut and no deeper: where the soil goes that it takes from under it (m2)."""
    middle = min(float(x[h.argmax()]), way + WIDTH / 2 + 0.3)                # as side.cpp chooses it
    change = c["again"] - h
    under, inwards, outwards = np.abs(x - middle) <= WIDTH / 2 + 0.03, x < middle - WIDTH / 2 - 0.03, x > middle + WIDTH / 2 + 0.03
    area = lambda use: float(change[use].sum() * step)                                         # noqa: E731
    return {"middle_m": round(middle, 3), "depth_m": c["again_depth"], "taken_m2": round(-area(under), 5), "into_first_rut_m2": round(area(inwards), 5), "outwards_m2": round(area(outwards), 5),
            "packed_m2": round(-float(change.sum() * step), 5), "top_before_m": round(float(h.max()), 4), "top_after_m": round(float(c["again"].max()), 4)}


def slopes(x: np.ndarray, h: np.ndarray, side: int, start: float) -> list[float] | None:
    """How steep the heap stands (degrees): towards the rut and outwards, between a fifth and four fifths of its height."""
    d = np.arange(-0.4, 1.9, 0.002)
    v = beside(x, h, side, start, d)
    top = int(v[d < 1.15].argmax())
    if v[top] < 0.03:
        return None
    foot = float(np.median(v[(d > d[top] + 0.5) & (d < d[top] + 0.7)]))
    out = []
    for step, low in ((-1, 0.0), (1, foot)):
        a = b = None
        i = top
        while 0 <= i < len(d) and b is None:
            part = (v[i] - low) / (v[top] - low)
            a = d[i] if a is None and part < 0.8 else a
            b = d[i] if part < 0.2 else None
            i += step
        out.append(round(float(np.degrees(np.arctan(0.6 * (v[top] - low) / abs(b - a)))), 0) if a is not None and b is not None and b != a else None)
    return out


def tests() -> dict:
    """The same with one thing changed: {name: (soil, number of the depth, {what: value})}. All on the coarser grid of "as it is"."""
    base = {"ways": [0.2, 0.4], "more": 0.4}
    grid = {("field", 1): 0.0145, ("soft", 1): 0.0242}
    out = {}
    for soil in SOILS:
        c = grid[soil, 1]
        i = inputs(soil, 1)
        for name, change in {
                "as it is": {}, "cohesion left 0": {"cohesion_left": 0.0}, "cohesion left 0.3": {"cohesion_left": 0.3},
                "loose after 0.5": {"shear_to_loose": 0.5}, "loose after 2": {"shear_to_loose": 2.0},
                "swell 1.0": {"swell": 1.0}, "swell 1.25": {"swell": 1.25}, "swells 0.1": {"swells": 0.1}, "rub side 0.2": {"rub_side": 0.2}, "rub sole 0.8": {"rub_sole": 0.8}, "rub sole 0.1": {"rub_sole": 0.1},
                "speed 0.5": {"side_speed": 0.5}, "speed 2": {"side_speed": 2.0}, "half as stiff": {"young": i["young"] / 2},
                "packed before half": {"packed_before": i["packed_before"] / 2}, "wall 0.1 m": {"wall": 0.1},
                "smaller steps of time": {"courant": 0.3}, "wider ground": {"still": 1.8, "still_deep": 0.9 * i["high"]}, "same load": {"carry": 1}, "strong when packed": {"strong": 1}, "a second track": {"again": 0.2}, "half the depth on the way out": {"deeper": 0.5}}.items():
            out[f"{soil}, {name}"] = (soil, 1, {**base, "dx": c, **change})
    out["soft 250, wall 0.1 m"] = ("soft", 2, {**base, "dx": 0.0302, "wall": 0.1})
    out["soft 250, as it is"] = ("soft", 2, {**base, "dx": 0.0302})
    # finer and coarser
    for soil, k, cells in (("field", 0, (0.0145, 0.0102)), ("field", 1, (0.0102,)), ("field", 2, (0.0181,)), ("soft", 0, (0.0181,)), ("soft", 1, (0.0181,)), ("soft", 2, (0.0181, 0.0242))):
        for c in cells:
            out[f"{soil} {OLD['cases'][f'depth_{soil}'][k]}, cell {c}"] = (soil, k, {**base, "dx": c})
    for soil, k, c in (("field", 0, 0.0051), ("field", 1, 0.0064), ("soft", 1, 0.0102), ("soft", 2, 0.0121)):
        out[f"{soil} {OLD['cases'][f'depth_{soil}'][k]}, cell {c}"] = (soil, k, {"ways": [0.2], "more": 0.2, "dx": c})
    # nothing moves sideways, on the piece of ground and with the steps of sim/track_print: has to give its profile
    for (soil, k), (c, *_rest) in PRESS.items():
        out[f"{soil} {OLD['cases'][f'depth_{soil}'][k]}, W9"] = (soil, k, {"ways": [], "more": 0, "still": 0, "dx": c, "courant": 0.4, "settle": 0.25})
    return out


def main() -> None:
    folder, only_read = Path(sys.argv[1]).resolve(), "--read" in sys.argv
    only = [a[7:] for a in sys.argv if a.startswith("--only=")]
    DATA.mkdir(exist_ok=True)

    def one(job):
        name, soil, k, change, threads = job
        r = run(folder, name.replace(" ", "_").replace(",", ""), {**inputs(soil, k), **change}, threads, only_read)
        depth = OLD["cases"][f"depth_{soil}"][k] / 1000
        print("done:", name, flush=True)
        return name, r, {"soil": soil, "depth_m": depth, "change": change, **summary(r, depth)}

    if "--tests" in sys.argv:
        jobs = [(n, s, k, c, 1) for n, (s, k, c) in tests().items() if not only or any(o in n for o in only)]
        with ThreadPoolExecutor(4) as pool:
            done = list(pool.map(one, jobs))
        if only:
            return
        book = {}
        for name, r, line in done:
            for c in line["cases"].values():
                c.pop("height_m")
            if name.endswith("W9"):
                line["surface"] = {"x_m": np.arange(-3, 3.001, 0.02).round(3).tolist(), "top_m": np.interp(np.arange(-3, 3.001, 0.02), r["x"], r["cases"][0, 0.0]["top"]).round(5).tolist()}
            book[name] = line
        (DATA / "tests.json").write_text(json.dumps(book, ensure_ascii=False, indent=0), encoding="utf-8")
        return
    jobs = [(f"{s} {OLD['cases'][f'depth_{s}'][k]}", s, k, {}, 2) for s in SOILS for k in (2, 1, 0)]
    if only:
        jobs = [j for j in jobs if any(o in j[0] for o in only)]
    with ThreadPoolExecutor(2) as pool:
        done = list(pool.map(one, jobs))
    if only:
        return
    book, wide = {}, np.arange(-2.4, 3.2001, 0.01)
    for name, r, line in done:
        line["x_m"] = [-2.4, 0.01]
        line["profiles_mm"] = {f"{m}_{w:g}": (1000 * np.interp(wide, r["x"], c["fill"], left=0, right=0)).round(1).tolist() for (m, w), c in r["cases"].items()}
        book[name] = line
    (DATA / "side.json").write_text(json.dumps(book, ensure_ascii=False, indent=0), encoding="utf-8")


if __name__ == "__main__":
    main()
