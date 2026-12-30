"""Gets the weather of early 1943 at Point 174 from ERA5 into data/weather_1943.npz (not in git).

    python fetch_weather.py          about five minutes, some 1.5 GB pass through, nothing of it is kept but 4 x 4 points

Source: the copy of ERA5 that Google keeps for the public (ARCO-ERA5, no account needed), hourly on 0.25 degrees since 1940:
one compressed file for each hour and quantity, all the world in it. Only the 512 kB piece with Tunisia is read of each.
"""
from __future__ import annotations

import datetime as dt
import http.client
import os
import ssl
import struct
import sys
import urllib.parse
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor
from pathlib import Path
from threading import local

import numpy as np

HERE = Path(__file__).parent
HOST = "storage.googleapis.com"
STORE = "/gcp-public-data-arco-era5/ar/full_37-1h-0p25deg-chunk-1.zarr-v3"
ROWS, COLS = range(212, 216), range(37, 41)          # 37.00 .. 36.25 N, 9.25 .. 10.00 E
START, END = dt.datetime(1943, 2, 1), dt.datetime(1943, 4, 30)
CLOSE = dt.datetime(1943, 4, 20), dt.datetime(1943, 4, 28)

ALWAYS = ["total_precipitation", "surface_runoff", "sub_surface_runoff"]                     # every hour from START
DAILY = [f"volumetric_soil_water_layer_{k}" for k in (1, 2, 3, 4)] + ["2m_temperature", "potential_evaporation"]     # 12 UTC of every day
HOURLY = ["10m_u_component_of_wind", "10m_v_component_of_wind", "instantaneous_10m_wind_gust", "2m_temperature", "2m_dewpoint_temperature",
          "surface_pressure", "mean_sea_level_pressure", "total_cloud_cover", "low_cloud_cover", "medium_cloud_cover", "high_cloud_cover",
          "boundary_layer_height", "skin_temperature", "volumetric_soil_water_layer_1", "volumetric_soil_water_layer_2",
          "surface_solar_radiation_downwards", "surface_solar_radiation_downward_clear_sky"]
FIXED = ["land_sea_mask", "geopotential_at_surface", "soil_type"]
YEARS = range(1991, 2021)                            # the same day of these years, to say whether 1943 was wet
here = local()


def hour(t: dt.datetime) -> int:
    return round((t - dt.datetime(1900, 1, 1)).total_seconds() / 3600)


def connect() -> http.client.HTTPSConnection:
    context = ssl.create_default_context(cafile=os.environ.get("SSL_CERT_FILE"))
    proxy = os.environ.get("HTTPS_PROXY") or os.environ.get("https_proxy")
    if not proxy:
        return http.client.HTTPSConnection(HOST, timeout=60, context=context)
    p = urllib.parse.urlparse(proxy)
    c = http.client.HTTPSConnection(p.hostname, p.port, timeout=60, context=context)
    c.set_tunnel(HOST, 443)
    return c


def part(path: str, first: int, last: int) -> bytes:
    for attempt in range(5):
        try:
            if getattr(here, "line", None) is None:
                here.line = connect()
            here.line.request("GET", path, headers={"Range": f"bytes={first}-{last}"})
            answer = here.line.getresponse()
            body = answer.read()
            if answer.status == 206:
                return body
            if answer.status == 404:
                raise FileNotFoundError(path)
        except (http.client.HTTPException, OSError) as error:
            if isinstance(error, FileNotFoundError) or attempt == 4:
                raise
        here.line = None
    raise RuntimeError(path)


def lz4(data: bytes, enough: int) -> bytearray:
    """An LZ4 block, up to the byte that is wanted."""
    out, at = bytearray(), 0
    while at < len(data) and len(out) < enough:
        token = data[at]
        at += 1
        n = token >> 4
        if n == 15:
            while True:
                n += data[at]
                at += 1
                if data[at - 1] != 255:
                    break
        out += data[at:at + n]
        at += n
        if at >= len(data):
            break
        back = data[at] | data[at + 1] << 8
        at += 2
        n = token & 15
        if n == 15:
            while True:
                n += data[at]
                at += 1
                if data[at - 1] != 255:
                    break
        n += 4
        start = len(out) - back
        if back >= n:
            out += out[start:start + n]
        else:
            out += (out[start:] * (n // back + 1))[:n]
    return out


def points(job: tuple[str, int]) -> np.ndarray:
    """One quantity at one hour on ROWS x COLS (blosc 1: blocks, each split into the 1st, 2nd .. bytes of the numbers)."""
    name, when = job
    path = f"{STORE}/{name}/{when}.0.0"
    wanted = np.array([r * 1440 + c for r in ROWS for c in COLS])
    head = part(path, 0, 63)
    _, _, flags, size, total, block, _ = struct.unpack("<BBBBIII", head[:16])
    if flags & 2:                                    # stored as it is
        lo = 16 + 4 * int(wanted.min())
        raw = np.frombuffer(part(path, lo, 16 + 4 * int(wanted.max()) + 3), "<f4")
        return raw[wanted - wanted.min()].reshape(len(ROWS), len(COLS))
    count = -(-total // block)
    which = int(wanted.min()) * 4 // block
    if int(wanted.max()) * 4 // block != which or flags & 0x10 or not flags & 1 or size != 4:
        raise RuntimeError(f"{path}: not packed as expected")
    starts = list(struct.unpack(f"<{count}I", head[16:16 + 4 * count])) + [struct.unpack("<I", head[12:16])[0]]
    body = part(path, starts[which], sorted(starts)[sorted(starts).index(starts[which]) + 1] - 1)
    inside = wanted - which * block // 4
    enough, each = int(inside.max()) + 1, block // 4
    planes, at = [], 0
    for _ in range(4):
        n = struct.unpack_from("<I", body, at)[0]
        stream = body[at + 4:at + 4 + n]
        planes.append(np.frombuffer(bytes((stream if n == each else lz4(stream, enough))[:enough]), "u1")[inside])
        at += 4 + n
    return np.stack(planes, axis=-1).copy().view("<f4").reshape(len(ROWS), len(COLS))


def work(jobs: list[tuple[str, int]]) -> list[np.ndarray]:
    with ThreadPoolExecutor(4) as pool:
        return list(pool.map(points, jobs))


def main() -> None:
    span = lambda a, b, step: [hour(a) + k for k in range(0, hour(b) - hour(a) + 24, step)]
    noon = hour(dt.datetime(1943, 4, 24, 12))
    sets = {name: span(START, END, 1) for name in ALWAYS}
    sets |= {f"daily:{name}": [h + 12 for h in span(START, END, 24)] for name in DAILY}
    sets |= {f"hourly:{name}": span(*CLOSE, 1) for name in HOURLY}
    sets |= {f"fixed:{name}": [noon] for name in FIXED}
    sets |= {f"years:{name}": [hour(dt.datetime(y, 4, 24, 12)) for y in YEARS] for name in DAILY[:4]}
    jobs = [(name.split(":")[-1], h) for name, hours in sets.items() for h in hours]
    pieces = [jobs[k:k + 48] for k in range(0, len(jobs), 48)]
    got = []
    with ProcessPoolExecutor(6) as pool:
        for k, some in enumerate(pool.map(work, pieces)):
            got += some
            if k % 20 == 0:
                print(f"{len(got)} of {len(jobs)}", flush=True)
    out, at = {}, 0
    for name, hours in sets.items():
        out[name] = np.stack(got[at:at + len(hours)])
        out[f"{name}@"] = np.array(hours)            # hours since 1900-01-01 00 UTC
        at += len(hours)
    target = HERE / "data" / "weather_1943.npz"
    target.parent.mkdir(exist_ok=True)
    np.savez_compressed(target, lat=[90 - 0.25 * r for r in ROWS], lon=[0.25 * c for c in COLS], **out)
    print(target, f"{sum(len(h) for h in sets.values())} hours")


if __name__ == "__main__":
    sys.exit(main())
