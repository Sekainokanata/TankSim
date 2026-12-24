"""The hills around the vehicle, which send the sound of the guns back -> data/surroundings.json.

    pip install tifffile imagecodecs
    python3 tools/make_surroundings.py <Copernicus DEM tile, GeoTIFF of 1 degree> [latitude longitude]

Without a place: Point 174 (Gueriat el Atach, Tunisia), where Tiger 131 was captured; tile
Copernicus_DSM_COG_10_N36_00_E009_00_DEM.tif of the public bucket copernicus-dem-30m. The place is the
origin of the level's world, x east and y north. src/echo.cpp turns the heights into echoes; put a finer or
another grid into the same file when the landscape changes.

returned: the share of the energy the ground scatters, per octave: what grass on soil does not swallow (Miki,
as the ground under the vehicle, mean over the angles) x SCATTERED, an ESTIMATE; the rest leaves as from a mirror.
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

from pyroot import PY_ROOT  # noqa: E402

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PY_ROOT / "tank_propagation_sound"))
sys.dont_write_bytecode = True
from tprop.ground import surface_impedance  # noqa: E402

PLACE = (36.6655, 9.7295)
STEP, HALF = 30.0, 87                        # m, points on each side of the place: 2.6 km
BANDS = [31.5 * 2**k for k in range(9)]
SCATTERED = 0.5
SIGMA = 200.0                                # kPa s/m2, grass (tank_weapon_sound ground_sigma)


def grass():
    th = np.radians(np.arange(0.5, 90, 1))
    out = []
    for f in BANDS:
        z = complex(surface_impedance(f, SIGMA))
        r = np.abs((z * np.cos(th) - 1) / (z * np.cos(th) + 1)) ** 2
        out.append(round(SCATTERED * float((r * np.sin(2 * th)).sum() / np.sin(2 * th).sum()), 4))
    return out


def main():
    import tifffile
    tile = tifffile.imread(sys.argv[1]).astype(float)
    lat, lon = map(float, sys.argv[2:4]) if len(sys.argv) > 3 else PLACE
    rows, cols = tile.shape
    m = 111320.0                             # per degree of latitude
    at = np.arange(-HALF, HALF + 1) * STEP
    i = (math.ceil(lat) - (lat + at / m)) * rows - 0.5
    j = (lon + at / (m * math.cos(math.radians(lat))) - math.floor(lon)) * cols - 0.5
    assert i.min() >= 0 and j.min() >= 0 and i.max() < rows - 1 and j.max() < cols - 1, "the place is too near the edge of the tile"
    i0, j0 = i.astype(int), j.astype(int)
    u, v = (i - i0)[:, None], (j - j0)[None, :]
    h = lambda a, b: tile[np.ix_(i0 + a, j0 + b)]  # noqa: E731
    z = (1 - u) * ((1 - v) * h(0, 0) + v * h(0, 1)) + u * ((1 - v) * h(1, 0) + v * h(1, 1))
    out = {"about": "heights around the vehicle that echo the guns (tools/make_surroundings.py): row by row from the south-west, x east, y north",
           "source": "Copernicus DEM GLO-30, (c) DLR e.V. 2010-2014 and (c) Airbus Defence and Space GmbH 2014-2018 provided under COPERNICUS "
                     "by the European Union and ESA; all rights reserved",
           "place": [lat, lon], "step_m": STEP, "x0": -HALF * STEP, "y0": -HALF * STEP, "columns": len(at),
           "bands_hz": BANDS, "returned": grass(), "heights_dm": np.round(10 * z).astype(int).ravel().tolist()}
    (HERE / "data" / "surroundings.json").write_text(json.dumps(out, separators=(",", ":")) + "\n", encoding="utf-8")
    print(f"{len(at)} x {len(at)} points, {z.min():.0f} to {z.max():.0f} m, {z[HALF, HALF]:.0f} m at the place; returned {out['returned']}")


if __name__ == "__main__":
    main()
