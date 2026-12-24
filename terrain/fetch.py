"""Gets the elevation and the satellite image of tunisia.yaml into data/ (not in git).

    pip install -r requirements.txt
    python fetch.py
"""
from pathlib import Path

import numpy as np
import rasterio
import yaml
from rasterio.enums import Resampling
from rasterio.warp import transform_bounds
from rasterio.windows import from_bounds

HERE = Path(__file__).parent
DEM = "https://copernicus-dem-30m.s3.amazonaws.com/{0}/{0}.tif"
TILES = [f"Copernicus_DSM_COG_10_N36_00_E0{e:02d}_00_DEM" for e in (9, 10)]
IMAGE = "https://sentinel-cogs.s3.us-west-2.amazonaws.com/sentinel-s2-l2a-cogs/32/S/NF/2026/4/S2A_32SNF_20260419_1_L2A/TCI.tif"


def main() -> None:
    p = yaml.safe_load((HERE / "tunisia.yaml").read_text(encoding="utf-8"))
    cx, cy = p["centre"]["value"]
    out = HERE / "data"
    out.mkdir(exist_ok=True)

    # both tiles on one grid of degrees, no resampling
    far = p["rings"][-1][0] + 2000
    west, south, east, north = transform_bounds("EPSG:32632", "EPSG:4326", cx - far, cy - far, cx + far, cy + far)
    parts = []
    for tile in TILES:
        with rasterio.open(DEM.format(tile)) as f:
            b = f.bounds
            w = from_bounds(max(west, b.left), max(south, b.bottom), min(east, b.right), min(north, b.top), f.transform)
            w = w.round_offsets().round_lengths()
            parts.append(f.read(1, window=w))
            if tile == TILES[0]:
                t = f.window_transform(w)
    dem = np.concatenate(parts, axis=1).astype("f4")
    np.savez_compressed(out / "dem.npz", height=dem, west=t.c, north=t.f, step=t.a)

    with rasterio.open(IMAGE) as f:
        for name, half, step in (("near", 4040, 10), ("far", p["rings"][-1][0] + 400, 40)):
            n = 2 * half // step
            image = f.read(window=from_bounds(cx - half, cy - half, cx + half, cy + half, f.transform), out_shape=(3, n, n),
                           resampling=Resampling.average)
            np.savez_compressed(out / f"image_{name}.npz", rgb=image, half=half, step=step)
            print(name, image.shape, image.mean(axis=(1, 2)))
    print("dem", dem.shape, dem.min(), dem.max())


if __name__ == "__main__":
    main()
