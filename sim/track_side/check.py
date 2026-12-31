"""Checks the soil beside a turning track (build.py, export.py): against sim/track_print, against itself, against measurements.

    python sim/track_side/check.py [folder with the program table_check]

Reads data/side.json, data/tests.json and TigerSideTable.h; build.py --tests has made the second.
"""
from __future__ import annotations

import json
import subprocess
import sys

import numpy as np

import build as B
import export

BOOK = json.loads((B.DATA / "side.json").read_text(encoding="utf-8"))
TESTS = json.loads((B.DATA / "tests.json").read_text(encoding="utf-8"))
OLD = json.loads((B.ROOT / "sim/track_print/data/press.json").read_text(encoding="utf-8"))
RESULTS = []


def say(name: str, ok, text: str) -> None:
    RESULTS.append(bool(ok))
    print(f"{'ok  ' if ok else 'FAIL'} {name}: {text}")


# ---- nothing moves sideways: the soil of sim/track_print, on its grid and its piece of ground
for name in OLD:
    new, old = TESTS[f"{name.replace('_', ' ')}, W9"], OLD[name]
    x, top = np.array(new["surface"]["x_m"]), np.array(new["surface"]["top_m"]) * 1000
    away = np.array(old["away_mm"])
    shape = np.array(old["shape_per_mm"])
    was = shape / shape.max() * old["rise_mm"]
    use = (away >= 40) & (away <= 1900)
    both = [np.maximum(np.interp(s * (362.5 + away[use]) / 1000, x, top), 0) for s in (1, -1)]
    worst = max(np.abs(v - was[use]).max() for v in both)
    area = [v.sum() / was[use].sum() for v in both]
    say(f"way 0 as in track_print, {name}", worst < max(1.5, 0.1 * old["rise_mm"]) and max(abs(a - 1) for a in area) < 0.05,
        f"profile within {worst:.1f} mm (rises {old['rise_mm']} mm), volume beside {100 * (area[0] - 1):+.1f} / {100 * (area[1] - 1):+.1f} %, pressure {new['pressure_kPa']} against {old['pressure_kPa']} kPa")

say("width of the track", abs(B.values("running_gear.yaml")["track"]["width"] / 1000 - B.WIDTH) < 1e-9, f"{B.WIDTH} m, as in running_gear.yaml")

# ---- the table
height, wider = export.tables()
say("way 0 and depth 0 add nothing", not height[:, :, :, 0].any() and not height[:, :, :, :, 0].any() and not wider[..., 0].any(), "all zero")
if len(sys.argv) > 1:
    program = next(p for p in B.Path(sys.argv[1]).resolve().rglob("table_check*") if p.is_file() and p.suffix in ("", ".exe"))
    lines = subprocess.run([str(program)], check=True, capture_output=True, text=True).stdout.splitlines()
    h, w = (np.array(line.split(), float) for line in lines[2:4])
    say("header against data", np.abs(h - height.ravel()).max() < 6e-5 and np.abs(w - wider.ravel()).max() < 6e-4, f"{h.size} heights and {w.size} widths, largest difference {1000 * np.abs(h - height.ravel()).max():.2f} mm")

# ---- volume: the rut has grown by what stands beside it and what is packed closer
worst, coarse = [], []
for name, d in BOOK.items():
    for key, c in d["cases"].items():
        if "moved_m2" in c:
            worst.append((abs(c["rut_more_m2"] - c["up_more_m2"] - c["closer_more_m2"]), d["depth_m"] * B.WIDTH, f"{name} {key}"))
            if c["heap_m2"][0] > 0.004:
                v = np.array(c["height_m"][0])
                coarse.append((abs((v.sum() - (v[0] + v[-1]) / 2) * 0.05 / c["heap_m2"][0] - 1), f"{name} {key}"))
part = max(e / rut for e, rut, _ in worst)
say("volume", part < 0.01, f"growth of the rut = heaps + packed within {1000 * max(worst)[0]:.2f} litres per metre ({max(worst)[2]}), {100 * part:.2f} % of the rut")
say("steps of 5 cm hold the volume of the heap", max(coarse)[0] < 0.1, f"within {100 * max(coarse)[0]:.1f} % ({max(coarse)[1]}), half of the cases within {100 * float(np.median([v for v, _ in coarse])):.0f} %")

# ---- grids: the table against the finest other grid that was tried
print("     grid (m): highest point (m) and volume (m2) beside the side pushed first, there but not back, way 0.2 (0.4) m")
for name, d in BOOK.items():
    soil, depth = name.split()
    k = B.OLD["cases"][f"depth_{soil}"].index(int(depth))
    own = B.P["grid"][f"cell_{soil}"][k]
    rows = {own: d["cases"]}
    for label, v in TESTS.items():
        if label.startswith(name + ", cell") or (k == 1 and label == f"{soil}, as it is"):
            if v["change"]["dx"] != own:
                rows[v["change"]["dx"]] = v["cases"]
    for cell in sorted(rows):
        c = rows[cell]
        far = c.get("0_0.4")
        print(f"       {name:9s} {cell:.4f} {'table' if cell == own else '     '}  {c['0_0.2']['top_m'][0]:.3f} {'(%.3f)' % far['top_m'][0] if far else '':8s} {c['0_0.2']['heap_m2'][0]:.4f} {'(%.4f)' % far['heap_m2'][0] if far else ''}")
    other = min(c for c in rows if c != own)
    a, b = d["cases"]["0_0.2"], rows[other]["0_0.2"]
    off, vol = a["top_m"][0] / b["top_m"][0] - 1, a["heap_m2"][0] / b["heap_m2"][0] - 1
    say(f"grid, {name}", abs(off) < 0.2 and abs(vol) < 0.15, f"table against cells of {1000 * other:.1f} mm: height {100 * off:+.0f} %, volume {100 * vol:+.0f} %")

# ---- what the estimates do
print("     other values: highest point (m), volume (m2), steepness (deg) of the heap, force on the side at the end (kN/m); way 0.2 / 0.4 m")
for soil in B.SOILS:
    for name, d in TESTS.items():
        if name.startswith(soil + ", ") or (name.startswith("soft 250, ") and soil == "soft" and "cell" not in name and "W9" not in name):
            a, b, back = d["cases"]["0_0.2"], d["cases"]["0_0.4"], d["cases"]["1_0.4"]
            print(f"       {name:38s} {a['top_m'][0]:.3f} {b['top_m'][0]:.3f}  {a['heap_m2'][0]:.4f} {b['heap_m2'][0]:.4f}  {b['slope_deg']}  {a['ahead_N'] / 1000:.1f} {b['ahead_N'] / 1000:.1f}"
                  f"   back again: other side {back['top_m'][1]:.3f} m {back['heap_m2'][1]:.4f} m2, depth {b['depth_end_m']:.3f}")
for soil in B.SOILS:
    a, b = TESTS[f"{soil}, as it is"]["cases"]["0_0.4"], TESTS[f"{soil}, wider ground"]["cases"]["0_0.4"]
    say(f"ground held still far away, {soil}", abs(b["top_m"][0] / a["top_m"][0] - 1) < 0.05, f"height {a['top_m'][0]:.3f} m, with more ground that may move {b['top_m'][0]:.3f} m")

# ---- a second track over the heap
for soil in B.SOILS:
    for key, c in TESTS[f"{soil}, a second track"]["cases"].items():
        if "again" in c:
            a = c["again"]
            print(f"     second track over the heap, {soil}, way {key[2:]} m: down to {a['depth_m']:.3f} m; of {1000 * a['taken_m2']:.0f} litres per metre {1000 * a['into_first_rut_m2']:.0f} go into the first rut,"
                  f" {1000 * a['outwards_m2']:.0f} outwards, {1000 * a['packed_m2']:.0f} are packed; top {a['top_before_m']:.3f} -> {a['top_after_m']:.3f} m")

# ---- the side: with the same depth all the way only the side pushed first gets a heap
low = max((c["top_m"][1] - d["cases"]["0_0"]["top_m"][1], f"{n} {k}") for n, d in BOOK.items() for k, c in d["cases"].items() if k.startswith("0_"))
back = max((c["heap_m2"][1] / c["heap_m2"][0], f"{n} {k}") for n, d in BOOK.items() for k, c in d["cases"].items() if k in ("1_0.1", "1_0.2", "1_0.4", "1_0.8"))
print(f"     other side, not back: at most {1000 * low[0]:.1f} mm more than without the way; there and back: at most {100 * back[0]:.0f} % of the volume of the first side ({back[1]})")

# ---- measurements
deep = {n: d for n, d in BOOK.items() if 0.02 <= d["depth_m"] <= 0.15}
tops = [(c["top_m"][0], f"{n} mm, {k.split('_')[1]} m") for n, d in deep.items() for k, c in d["cases"].items() if k.startswith("0_") and 0.1 <= float(k[2:]) <= 0.4]
print(f"     M1A2 (SR 98-8): lips of up to 10-20 cm on ruts of 2-15 cm, turns included. Here, ways 0.1-0.4 m, ruts of 2-8 cm: {min(tops)[0]:.3f} m ({min(tops)[1]}) to {max(tops)[0]:.3f} m ({max(tops)[1]})")

print(f"{sum(RESULTS)} of {len(RESULTS)} passed")
sys.exit(not all(RESULTS))
