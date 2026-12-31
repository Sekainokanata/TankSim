"""What the game shows of the prints, without Unreal (soil_check.cpp).

    python sim/track_print/soil_check.py <folder with the programs> cad/out/vehicle/drive.txt [folder for the pictures]
"""
from __future__ import annotations

import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from PIL import Image

HERE = Path(__file__).resolve().parent


def main() -> None:
    program, values = Path(sys.argv[1]).resolve() / "soil_check", Path(sys.argv[2]).resolve()
    with tempfile.TemporaryDirectory() as tmp:
        out = Path(sys.argv[3]).resolve() if len(sys.argv) > 3 else Path(tmp)
        sheet = np.asarray(Image.open(HERE / "prints.png")).astype("<u2")
        raw = Path(tmp) / "prints.raw"
        sheet.tofile(raw)

        def one(job):
            name, *rest = job
            ppm = Path(tmp) / f"{name}.ppm"
            p = subprocess.run([program, values, raw, str(sheet.shape[1]), str(sheet.shape[0]), rest[0], ppm, *map(str, rest[1:])], capture_output=True, text=True)
            if p.returncode in (0, 1) and ppm.exists():
                Image.open(ppm).save(out / f"{name}.png")
            return name, p
        with ThreadPoolExecutor(3) as pool:
            done = list(pool.map(one, [("field", "field", 11), ("soft", "soft", 13), ("turn", "field", 12, 5), ("soft_turn", "soft", 14, 6)]))
        for name, p in done:
            print(f"-- {name}\n{p.stdout}{p.stderr}", end="")
        sys.exit(any(p.returncode for _, p in done))


if __name__ == "__main__":
    main()
