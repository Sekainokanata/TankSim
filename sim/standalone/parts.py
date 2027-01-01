"""What each setting saves, from a folder of -TankTry (UE/TankSim/Source/TankSim/Standalone/TankTry.h).

    python sim/standalone/parts.py <folder>          writes <folder>/parts.txt as well; also for a run that was broken off
    python sim/standalone/parts.py <a>.csv <b>.csv   files of -TankBenchParts beside each other, rows of 0.05 ms and more
"""
from __future__ import annotations

import csv
import json
import sys
from pathlib import Path


def means(file: Path) -> dict[str, float]:
    """Mean of each row of the CSV profiler over the frames; without the first and the last tenth."""
    with open(file, encoding="utf-8", errors="replace", newline="") as f:
        rows = list(csv.reader(f))
    names = max((r for r in rows if "FrameTime" in r), key=len)      # once more at the end, with those that came later
    data = [r for r in rows if r and "FrameTime" not in r and not r[0].startswith("[")]
    data = data[len(data) // 10: len(data) - len(data) // 10]
    out = {}
    for k, name in enumerate(names):
        try:
            values = [float(r[k]) for r in data if k < len(r) and r[k]]
        except ValueError:                                           # the events
            continue
        if values and name:
            out[name] = sum(values) / len(data)
    return out


def beside(files: list[Path]) -> str:
    got = [means(f) for f in files]
    lines = ["".join(f"{f.stem[-22:]:>24}" for f in files)]
    for start in ("FrameTime", "GameThreadTime", "RenderThreadTime", "RHIThreadTime", "GPUTime", "Exclusive/RenderThread", "Exclusive/GameThread", "GPU/"):
        names = {n for g in got for n in g if n.startswith(start) and max(g.get(n, 0) for g in got) >= 0.05}
        for n in sorted(names, key=lambda n: -got[0].get(n, 0)):
            lines.append("".join(f"{g.get(n, 0):24.2f}" for g in got) + f"   {n}")
    return "\n".join(lines) + "\n"


def main(folder: Path) -> str:
    tries = [json.loads(line) for line in (folder / "tries.jsonl").read_text(encoding="utf-8").splitlines() if line.strip()]
    got = []
    for t in tries:
        file = folder / t["csv"]
        try:
            got.append(means(file))
        except (OSError, ValueError) as error:
            got.append({})
            print(f"{file}: {error}")
    views = [t.get("view", "usual") for t in tries]
    plain = [k for k, t in enumerate(tries) if t["name"] == "plain" and views[k] == views[0]]
    lines = [f"{folder.name}, {tries[0]['viewport']}", "", "without any setting, one after the other:"]
    for k in [k for k, t in enumerate(tries) if t["name"] == "plain"]:
        t = tries[k]
        lines.append(f"  {1000 / t['ms']:6.1f} fps  {t['ms']:6.2f} ms  game {t['game_ms']:5.2f}  render {t['render_ms']:5.2f}  gpu {t['gpu_ms']:5.2f}   last input {t['input_s_ago']:.0f} s ago   view: {views[k]}")
    lines += ["", f"without any setting, view: {views[0]}, mean, all rows of 0.05 ms and more, and the counts:"]
    rows = {n: sum(got[k].get(n, 0) for k in plain) / len(plain) for n in {n for k in plain for n in got[k]}}
    for start in ("Exclusive/RenderThread", "Exclusive/RHIThread", "RHIThread", "Exclusive/GameThread", "Exclusive/AllWorkers", "GPU", "DrawCall", "RHI/", "SceneCulling", "RayTracingGeometry"):
        for n in sorted((n for n in rows if n.startswith(start) and rows[n] >= 0.05), key=lambda n: -rows[n]):
            lines.append(f"  {rows[n]:12.2f}  {n}")
    lines += ["", "saved against the mean of the two measurements beside it, ms (+ = faster):",
              f"  {'':38}{'frame':>8}{'render':>8}{'gpu':>8}{'spread':>8}   rows that changed most"]
    for k, t in enumerate(tries):
        if t["name"] == "plain" or k + 1 >= len(tries) or views[k + 1] != views[k]:
            continue
        a, b = tries[k - 1], tries[k + 1]
        saved = [(a[n] + b[n]) / 2 - t[n] for n in ("ms", "render_ms", "gpu_ms")]
        parts = {}
        for n in set(got[k - 1]) | set(got[k]) | set(got[k + 1]):
            if n.startswith(("Exclusive/RenderThread", "Exclusive/GameThread", "GPU/")):
                parts[n] = (got[k - 1].get(n, 0) + got[k + 1].get(n, 0)) / 2 - got[k].get(n, 0)
        most = sorted(parts, key=lambda n: -abs(parts[n]))[:5]
        lines.append(f"  {(t['name'] if views[k] == views[0] else views[k] + ': ' + t['name'])[:37]:38}{saved[0]:8.2f}{saved[1]:8.2f}{saved[2]:8.2f}{abs(a['ms'] - b['ms']):8.2f}   "
                     + ", ".join(f"{n.removeprefix('Exclusive/')} {parts[n]:+.2f}" for n in most if abs(parts[n]) >= 0.05)
                     + (f"   NOT SET: {t['unknown']}" if t["unknown"] else ""))
    text = "\n".join(lines) + "\n"
    (folder / "parts.txt").write_text(text, encoding="utf-8")
    return text


if __name__ == "__main__":
    given = [Path(a) for a in sys.argv[1:]]
    print(main(given[0]) if given[0].is_dir() else beside(given))
