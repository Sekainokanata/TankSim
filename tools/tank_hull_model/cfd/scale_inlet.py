"""The stair-stepped inlet patch is smaller than the bore. Scale the inflow
pressure (and so the density, at the same T and U) by A_bore / A_patch so the
mass, momentum and energy fluxes are those of the full bore. Writes 0/p."""
import json, re, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
import foamio  # noqa
case = Path(sys.argv[1])
g = foamio.geometry(case)
s, n = g["boundary"]["inlet"]
a_patch = np.linalg.norm(g["fa"][s:s + n], axis=1).sum() * 4      # quarter model
fl = json.load(open(case / "inflow.json", encoding="utf-8"))
ratio = fl["state"]["bore_area"] / a_patch
txt = (case / "0.orig" / "p").read_text(encoding="utf-8")
def rep(m):
    return f"({m.group(1)} {float(m.group(2)) * ratio:.6e})"
head, tail = txt.split("inlet", 1)
tail = re.sub(r"\(([-\d.e+]+) ([-\d.e+]+)\)", rep, tail)
tail = re.sub(r"value uniform ([-\d.e+]+);", lambda m: f"value uniform {float(m.group(1))*ratio:.6e};", tail)
(case / "0" / "p").write_text(head + "inlet" + tail, encoding="utf-8")
fl["inlet_patch_area"] = a_patch; fl["inlet_scale"] = ratio
json.dump(fl, open(case / "inflow.json", "w", encoding="utf-8"), indent=1)
print(f"inlet patch {a_patch*1e4:.1f} cm2, bore {fl['state']['bore_area']*1e4:.1f} cm2, p scaled x{ratio:.3f}")
