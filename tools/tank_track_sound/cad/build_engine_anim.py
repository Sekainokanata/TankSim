"""Write the crank-cycle animation of the HL 230 crank mechanism.

Output: <out>/engine/anim_engine.json
  For every instance of assembly_engine.json, the 4x4 matrix (mm, column
  vectors, p_world = M @ p_local) at crank angles 0, step, 2*step ... 720 deg.
  The last sample (720 deg) closes the four-stroke cycle; the crankshaft
  matrix there equals the one at 0.

Usage: python build_engine_anim.py out [step_deg]
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

from tiger_cad import engine as en


def main() -> None:
    out_dir = Path(sys.argv[1] if len(sys.argv) > 1 else "out") / "engine"
    step = float(sys.argv[2]) if len(sys.argv) > 2 else 2.0
    out_dir.mkdir(parents=True, exist_ok=True)
    n = int(round(720.0 / step))
    angles = [i * step for i in range(n + 1)]
    names = [name for name, _, _ in en.assembly(0.0)]
    frames = {name: [] for name in names}
    for th in angles:
        for name, _, m in en.assembly(th):
            frames[name].append(np.asarray(m).round(4).flatten().tolist())
    fc = en.firing_check()
    data = {
        "units": "mm",
        "matrix_order": "row-major 4x4 flattened, column vectors (p_world = M @ p_local)",
        "frame": "same engine frame as assembly_engine.json",
        "rotation": en.ROTATION,
        "rotation_note": "crank turns about -X when ROTATION = -1 (right-hand rule)",
        "step_deg": step,
        "angles_deg": angles,
        "firing_deg": {str(k): v for k, v in sorted(fc["firing_deg"].items())},
        "instances": frames,
    }
    path = out_dir / "anim_engine.json"
    path.write_text(json.dumps(data, separators=(",", ":")), encoding="utf-8")

    # self check: each piston crown is highest at its own TDC, and the
    # crankshaft turns by exactly ROTATION * theta about X
    worst = 0.0
    tdc_err = 0.0
    for cyl in range(1, 13):
        throw, side = (cyl - 1, "left") if cyl <= 6 else (cyl - 7, "right")
        axis = en.bank_axis(side)
        tr = np.array([np.array(f).reshape(4, 4)[:3, 3] for f in frames[f"piston_{cyl:02d}"]])
        top = angles[int(np.argmax(tr @ axis))] % 360
        e = abs(top - en.tdc_angles(throw, side)) % 360
        tdc_err = max(tdc_err, min(e, 360 - e))
    c0 = np.array(frames["crankshaft"][0]).reshape(4, 4)
    for i, th in enumerate(angles):
        m = np.array(frames["crankshaft"][i]).reshape(4, 4)
        a = np.radians(en.ROTATION * th)
        rx = np.array([[1, 0, 0], [0, np.cos(a), -np.sin(a)], [0, np.sin(a), np.cos(a)]])
        worst = max(worst, float(np.abs(m[:3, :3] - rx @ c0[:3, :3]).max()))
    print(f"wrote {path} ({len(names)} instances x {len(angles)} samples, step {step} deg)")
    print("crank rotation check max error:", round(worst, 6))
    print("piston TDC check max error (deg):", round(tdc_err, 3), f"(<= step {step})")


if __name__ == "__main__":
    main()
