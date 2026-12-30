"""The sky and the wind for Unreal: python make_sky.py  (after build_terrain.py; some seconds)

out/sky.json     both kinds of weather of tunisia.yaml (sky), with the values of weather_1943-04.yaml worked in; read by ue/ue_tunisia.py
out/clouds.png   the low clouds from above, a square that repeats: red how thick, green finer lumps (0..1)

How dense the clouds are follows from the light: ERA5 says which part of the light of a clear day reaches the ground, and how
much of the sky low clouds cover. A cloud of optical depth t with water drops (g 0.85) lets 1 / (1 + 0.75 (1 - g) t) through.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
import yaml
from PIL import Image
from scipy import ndimage

HERE = Path(__file__).resolve().parent
OUT = HERE / "out"
SIZE, G = 1024, 0.85


def noise(length: float, spread: float, rng) -> np.ndarray:
    """Repeating noise with lumps about length pixels wide, 0..1 with the same number of points at each value."""
    f = np.hypot(np.fft.fftfreq(SIZE)[:, None], np.fft.fftfreq(SIZE)[None]) * length
    ring = np.exp(-0.5 * (np.log(np.maximum(f, 1e-6)) / spread) ** 2)
    a = np.fft.ifft2(np.fft.fft2(rng.standard_normal((SIZE, SIZE))) * ring).real
    return ranks(a)


def ranks(a: np.ndarray) -> np.ndarray:
    out = np.empty(a.size)
    out[np.argsort(a, axis=None)] = np.linspace(0, 1, a.size)
    return out.reshape(a.shape)


def field(cover: float, thin: float, rng) -> np.ndarray:
    """Thickness 0..1. Outside the covered part the cloud is not gone but thin: high cloud shines through the gaps."""
    metre = SIZE / 32000                                          # the picture is 32 km wide
    lumps = noise(2500 * metre, 0.45, rng) + 0.55 * noise(9000 * metre, 0.5, rng) + 0.22 * noise(700 * metre, 0.5, rng)
    a = ranks(lumps)
    gap = 1 - cover
    return np.where(a < gap, thin * (0.5 + 0.5 * a / gap), thin + (1 - thin) * (np.maximum(a - gap, 0) / cover) ** 0.8)


def through(depth: np.ndarray) -> np.ndarray:
    return 1 / (1 + 0.75 * (1 - G) * depth)


def overcast(s: dict, w: dict) -> dict:
    """The low clouds of the afternoon, for the hour of the sun in the picture."""
    k = int(round(s["utc"]))
    hour = lambda name: float(np.interp(s["utc"], w["hours"]["utc"], w["hours"][name]["value"]))  # noqa: E731
    t, wet = hour("temperature"), hour("humidity") / 100
    a = math.log(wet) + 17.625 * t / (243.04 + t)
    dew = 243.04 * a / (17.625 - a)
    base = w["place"]["grid_height"]["value"] + 125 * (t - dew)   # where rising air begins to make cloud
    cover = float(np.mean(w["hours"]["cloud_low"]["value"][k - 1:k + 1]))
    thick = field(cover, s["thin"], np.random.default_rng(1943))
    aim = w["afternoon"]["sun_part"]["value"] / s["high_cloud_lets_through"]
    lo, hi = 0.1, 200.0
    for _ in range(60):                                           # optical depth of the thickest cloud
        deep = (lo + hi) / 2
        lo, hi = (deep, hi) if through(deep * thick).mean() > aim else (lo, deep)
    rng = np.random.default_rng(24)
    fine = 0.6 * noise(40, 0.6, rng) + 0.4 * noise(12, 0.5, rng)
    Image.fromarray(np.round(255 * np.stack([thick, ranks(fine), 0 * thick], axis=-1)).astype("u1")).save(OUT / "clouds.png")
    # the part of the direct sun that comes through, at the height it has: thin cloud only
    sun = np.exp(-(deep * thick) / math.sin(math.radians(s["sun_height"]))).mean()
    u, v = w["afternoon"]["wind"]["value"]
    faster = (base / 10) ** (1 / 7)                               # wind at the height of the clouds, power law
    return {"cover": round(cover, 3), "dew_point": round(dew, 1), "base_m": round(base), "height_m": s["cloud_height"], "depth_most": round(deep, 2),
            "depth_mean": round(float((deep * thick).mean()), 2), "side_m": 32000, "drift": [round(u * faster, 2), round(v * faster, 2)],
            "sun_through": round(float(sun), 3)}


def main() -> None:
    p = yaml.safe_load((HERE / "tunisia.yaml").read_text(encoding="utf-8"))["sky"]
    w = yaml.safe_load((HERE / "weather_1943-04.yaml").read_text(encoding="utf-8"))
    out = {"use": p["use"], "kinds": {}}
    for name, s in p["kinds"].items():
        s = dict(s)
        if s.pop("from_weather", False):
            after = w["afternoon"]
            s |= {"wind": after["wind"]["value"], "gust": after["gust"]["value"], "temperature": after["temperature_sea"]["value"],
                  "density": after["density_sea"]["value"], "light": after["sun_part"]["value"], "clouds": overcast(s, w)}
        out["kinds"][name] = s
    if out["use"] not in out["kinds"]:
        raise RuntimeError(f"sky.use {out['use']} is not one of {list(out['kinds'])}")
    air = yaml.safe_load((HERE.parent / "cad/params/shots.yaml").read_text(encoding="utf-8"))["air"]
    now = out["kinds"][out["use"]]
    for name, mine in (("wind", now["wind"]), ("temperature", [now["temperature"]]), ("density", [now["density"]])):
        theirs = np.atleast_1d(air[name]["value"])
        if np.abs(theirs - mine).max() > 0.01 * np.abs(theirs).max():
            print(f"differs from cad/params/shots.yaml: air.{name} {mine} here, {theirs.tolist()} there")
    (OUT / "sky.json").write_text(json.dumps(out, indent=1), encoding="utf-8")
    print(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
