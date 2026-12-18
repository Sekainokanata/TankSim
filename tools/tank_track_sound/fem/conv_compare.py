"""Compare FEM runs at several mesh scales (2026-12-17 convergence check).

    python conv_compare.py            # prints a markdown table per part

For each part: the first 8 natural frequencies, and per octave band the
radiated "point mobility" figure  sum_modes (rad * gain_at_point)^2 / (eta*omega)
in dB, averaged (power) over the contact points. The finest mesh is the
reference. fem/out is the production run (mesh scale 1.0).
"""
import json
from pathlib import Path
import numpy as np

H = Path(__file__).parent
BANDS = [125, 250, 500, 1000, 2000, 4000, 8000]


def load(part):
    runs = {}
    for d in [H / "out", *sorted((H / "conv").glob("s*"))]:
        f = d / f"modes_{part}.json"
        if f.exists():
            j = json.loads(f.read_text(encoding="utf-8"))
            runs[float(j.get("mesh_scale", 1.0))] = j
    return dict(sorted(runs.items()))


def band_db(j):
    f = np.array(j["f_hz"]); rad = np.array(j["rad"]); eta = j["eta"]
    pts = list(j["gain"].keys())
    out = []
    for fc in BANDS:
        sel = (f >= fc / 2 ** 0.5) & (f < fc * 2 ** 0.5)
        tot = 0.0
        for p in pts:
            g = np.array(j["gain"][p])
            tot += np.sum((rad[sel] * g[sel]) ** 2 / (eta * 2 * np.pi * f[sel]))
        out.append(10 * np.log10(tot / len(pts)) if tot > 0 else np.nan)
    return np.array(out)


def table(part):
    runs = load(part)
    if not runs:
        return f"### {part}\n(no runs)\n"
    ref_s = min(runs)
    ref = runs[ref_s]
    lines = [f"### {part}", "", "| mesh scale | tets | dof | f1..f8 Hz | max |Δf| vs finest, first 8 | top f Hz |",
             "|---|---|---|---|---|---|"]
    fr = np.array(ref["f_hz"][:8])
    for s, j in runs.items():
        f = np.array(j["f_hz"][:8])
        d = np.max(np.abs(f / fr - 1)) * 100
        lines.append(f"| {s} | {j['elements']} | {j['dofs']} | {' '.join(f'{x:.0f}' for x in f)} | {d:.2f} % | {j['f_hz'][-1]:.0f} |")
    lines += ["", "band figure (dB, re finest mesh) per octave " + " / ".join(str(b) for b in BANDS) + " Hz", ""]
    b0 = band_db(ref)
    ftop = min(j["f_hz"][-1] for j in runs.values())      # bands above the last mode of any run are cut
    ok = [fc * 2 ** 0.5 <= ftop for fc in BANDS]
    # bands where the contact points sit on nodes of every mode carry no sound; their ratio means nothing
    ok = [k and not (np.isnan(x) or x < np.nanmax(b0) - 30) for k, x in zip(ok, b0)]
    for s, j in runs.items():
        b = band_db(j)
        lines.append(f"- scale {s}: " + " / ".join("—" if (not k) or np.isnan(x) or np.isnan(y) else f"{x - y:+.1f}"
                                                   for x, y, k in zip(b, b0, ok)))
    lines.append(f"(— : band not covered by the modes of every run (last mode of the coarsest set {ftop:.0f} Hz), or more than 30 dB below the strongest band because the contact points sit on nodes)")
    return "\n".join(lines) + "\n"


if __name__ == "__main__":
    for p in ("link", "wheel", "idler", "sprocket"):
        print(table(p))
