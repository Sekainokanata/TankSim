"""The weather of 24 April 1943 at Point 174 and the water in the dry beds, from data/weather_1943.npz (fetch_weather.py)
and the elevation (fetch.py):

    python weather.py        -> weather_1943-04.yaml   (about half a minute)

wind      ERA5 at 10 m above ground of its own smooth land, and the speed-up over the real hill (linear flow over low hills)
water     rain of each day -> what runs off (SCS curve number) -> flood wave of a small catchment -> depth in the bed of
          build_terrain.py (Manning); then what is left in hollows after so many days of seepage and evaporation
"""
from __future__ import annotations

import datetime as dt
from pathlib import Path

import numpy as np
import yaml
from scipy import ndimage

import heights as H

HERE = Path(__file__).parent
ROW, COL = 1, 2                                      # 36.75 N 9.75 E, the point nearest to 36.6655 N 9.7295 E
ERA5 = "ERA5(Copernicus C3S/ECMWF)、格子点 36.75 N 9.75 E。Google の公開の写し ARCO-ERA5"
DAY = dt.datetime(1943, 4, 24)
CURVE = {"dry": 63, "usual": 80, "wet": 91}          # SCS curve number: small grain on loam to clay loam (soil group C), the three states of moisture
ROUGH = 0.04                                         # Manning, earth bed with grass and stones
SEEP, EVAPORATE = 10.0, 5.0                          # mm a day out of a hollow: loam bed; ERA5 potential evaporation is of this size
LOCAL = 3.0                                          # a shower can bring this much more on one hill than on the mean of 25 km


def when(hours) -> list[dt.datetime]:
    return [dt.datetime(1900, 1, 1) + dt.timedelta(hours=int(h)) for h in hours]


def entry(value, unit: str, status: str, source: str) -> dict:
    fix = lambda v: float(f"{v:.4g}")
    return {"value": [fix(v) for v in value] if np.ndim(value) else fix(value), "unit": unit, "status": status, "source": source}


def speed_up(dem: H.Dem, towards: np.ndarray, places: dict) -> dict:
    """Wind over the hill over the wind on flat land at the same height above ground, 10 m: potential flow over a low hill."""
    half, cell = 6000, 30.0
    n = int(2 * half / cell)
    axis = (np.arange(n) + 0.5) * cell - half
    x, y = np.meshgrid(axis, axis)
    z = dem(x, y, curved=False)
    flat = ndimage.gaussian_filter(z, 2500 / cell, mode="nearest")            # the land that ERA5 already knows
    edge = np.outer(np.hanning(n), np.hanning(n)) ** 0.25
    ky, kx = np.meshgrid(2 * np.pi * np.fft.fftfreq(n, cell), 2 * np.pi * np.fft.fftfreq(n, cell), indexing="ij")
    k = np.hypot(kx, ky)
    k[0, 0] = 1
    along = kx * towards[0] + ky * towards[1]
    more = np.fft.ifft2(np.fft.fft2((z - flat) * edge) * along ** 2 / k * np.exp(-10 * k)).real
    return {name: float(1 + more[int((b + half) / cell), int((a + half) / cell)]) for name, (a, b) in places.items()}


def beds(p: dict, dem: H.Dem) -> list[dict]:
    """The beds inside the square, each at the place where it leaves it or is largest."""
    half, cell, g = 5000, 10.0, p["gullies"]
    axis = np.arange(-half, half + 1, cell)
    x, y = np.meshgrid(axis, axis)
    z = dem(x, y, curved=False)
    area = H.drainage(z, cell)
    inside = np.maximum(np.abs(x), np.abs(y)) <= p["half"]
    label, count = ndimage.label((area > g["from_area"]) & inside, np.ones((3, 3)))
    out = []
    for k in range(1, count + 1):
        cells = np.flatnonzero(label.ravel() == k)
        at = cells[np.argmax(area.ravel()[cells])]
        a, i, j = float(area.flat[at]), *np.unravel_index(at, z.shape)
        if len(cells) < 8:
            continue
        window = (slice(max(i - 15, 0), i + 16), slice(max(j - 15, 0), j + 16))
        high = z[window][area[window] > 0.3 * a]
        fall = max(float(np.ptp(high)) / 250, 0.005)
        deep = min(g["depth_at_1ha"] * (a / 1e4) ** g["power"], g["most"])
        out.append({"x": float(x.flat[at]), "y": float(y.flat[at]), "area": a, "slope": fall, "deep": deep,
                    "wide": max(deep * g["width_by_depth"], 3.0) / 2 + 1.0, "length": len(cells) * cell})
    return sorted(out, key=lambda b: -b["area"])


def runs_off(rain: float, curve: float) -> float:
    """mm that run off from a day's rain."""
    keeps = 25400 / curve - 254
    return max(rain - 0.2 * keeps, 0) ** 2 / (rain + 0.8 * keeps) if rain > 0.2 * keeps else 0.0


def depth(b: dict, flow: float) -> float:
    """Depth (m) of the water in the bed for a flow in m3/s: Manning in the rounded V of build_terrain.py."""
    d = np.linspace(0, 0.98 * b["deep"], 400)
    width = 2 * b["wide"] * np.sqrt(-np.log(1 - d / b["deep"]))
    section = np.concatenate([[0], np.cumsum((width[1:] + width[:-1]) / 2 * np.diff(d))])
    round_ = np.maximum(np.hypot(width, 2 * d), 1e-6)
    carries = section ** (5 / 3) / round_ ** (2 / 3) * np.sqrt(b["slope"]) / ROUGH
    return float(np.interp(flow, carries, d))


def flood(b: dict, off: float) -> tuple[float, float]:
    """Highest flow (m3/s) and the hours until it is over: triangular wave of the SCS, rain of two hours."""
    km2 = b["area"] / 1e6
    long = 1.4 * (km2 / 2.59) ** 0.6 * 1609                                   # Hack
    rise = 0.0195 * long ** 0.77 * b["slope"] ** -0.385 / 60                  # Kirpich, hours
    peak = 1.0 + 0.6 * rise
    return 0.208 * km2 * off / peak, 2.67 * peak


def main() -> None:
    p = yaml.safe_load((HERE / "tunisia.yaml").read_text(encoding="utf-8"))
    d = np.load(HERE / "data" / "weather_1943.npz")
    close = when(d["hourly:2m_temperature@"])
    today = [k for k, t in enumerate(close) if t.date() == DAY.date()]
    get = lambda name: d[f"hourly:{name}"][:, ROW, COL].astype(float)
    u, v = get("10m_u_component_of_wind"), get("10m_v_component_of_wind")
    t, dew = get("2m_temperature"), get("2m_dewpoint_temperature")
    vapour = lambda k: 611.2 * np.exp(17.62 * (k - 273.15) / (k - 30.03))
    after = [k for k in today if 12 <= close[k].hour <= 17]                   # the afternoon of the fight
    uv = np.array([u[after].mean(), v[after].mean()])
    towards = uv / np.linalg.norm(uv)

    # rain ends on the hour: 01 .. 24 make a day
    rain_at = when(d["total_precipitation@"])
    rain = {}
    for k, stamp in enumerate(rain_at):
        rain.setdefault((stamp - dt.timedelta(hours=1)).date(), []).append(np.maximum(d["total_precipitation"][k] * 1000, 0))
    rain = {day: np.sum(q, axis=0) for day, q in rain.items() if len(q) == 24}
    before = {day: float(q[ROW, COL]) for day, q in rain.items() if DAY.date() - dt.timedelta(days=60) <= day <= DAY.date()}
    most = {day: float(q.max()) for day, q in rain.items()}

    centre = p["centre"]["value"]
    dem = H.Dem(HERE / "data/dem.npz", centre, p["curvature_radius"])
    places = {n: H.place(centre, q) for n, q in p["places"].items() if n != "tiger_photo"}
    faster = speed_up(dem, towards, places)

    rows = beds(p, dem)
    events = [day for day in before if before[day] >= 2.5]
    for b in rows:
        b["then"], b["left"] = {}, 0.0
        for day in events:
            for name, how in (("usual", CURVE["usual"]), ("most", CURVE["wet"])):
                off = runs_off(before[day] if name == "usual" else max(LOCAL * before[day], most[day]), how)
                flow, hours = flood(b, off)
                b["then"][day, name] = depth(b, flow), hours
                if name == "most":                                             # a hollow as deep as half the wave, or 0.3 m at most
                    gone = (DAY.date() - day).days * (SEEP + EVAPORATE) / 1000
                    b["left"] = max(b["left"], min(0.5 * b["then"][day, name][0], 0.3) - gone)

    soil = {k: d[f"daily:volumetric_soil_water_layer_{k}"][list(before).index(DAY.date()) + (min(before) - min(rain)).days, ROW, COL] for k in (1, 2, 3, 4)}
    usual = {k: d[f"years:volumetric_soil_water_layer_{k}"][:, ROW, COL] for k in (1, 2, 3, 4)}
    sea = t + 0.0065 * 133
    pressure = get("mean_sea_level_pressure")
    air = pressure / (287.05 * sea) * (1 - 0.378 * vapour(dew) / pressure)

    series = lambda x, unit, what: entry(x, unit, "derived", f"{ERA5}。{what}")
    out = {
        "place": {"point_174": [36.6655, 9.7295], "grid_point": [36.75, 9.75], "grid_height": entry(133, "m", "derived", "ERA5 の格子の地面の高さ(実際の丘は 171 m)")},
        "hours": {
            "utc": [close[k].hour for k in today],
            "wind_east": series(u[today], "m/s", "地上 10 m、東へ"),
            "wind_north": series(v[today], "m/s", "地上 10 m、北へ"),
            "wind_speed": series(np.hypot(u, v)[today], "m/s", "地上 10 m"),
            "wind_from": series((np.degrees(np.arctan2(-u, -v)) % 360)[today], "deg", "風が来る方角(北 0、東 90)"),
            "gust": series(get("instantaneous_10m_wind_gust")[today], "m/s", "地上 10 m の突風"),
            "temperature": series(t[today] - 273.15, "deg C", "地上 2 m"),
            "humidity": series((100 * vapour(dew) / vapour(t))[today], "%", "気温と露点から"),
            "pressure": series(get("surface_pressure")[today] / 100, "hPa", "地面(133 m)"),
            "pressure_sea": series(pressure[today] / 100, "hPa", "海面"),
            "cloud": series(get("total_cloud_cover")[today], "", "空をおおう割合、全部"),
            "cloud_low": series(get("low_cloud_cover")[today], "", "低い雲(およそ 2 km まで)"),
            "cloud_medium": series(get("medium_cloud_cover")[today], "", "中くらいの雲"),
            "cloud_high": series(get("high_cloud_cover")[today], "", "高い雲"),
            "sun": series(get("surface_solar_radiation_downwards")[today] / 3600, "W/m2", "地面に届く日射(前の1時間の平均)"),
            "sun_clear": series(get("surface_solar_radiation_downward_clear_sky")[today] / 3600, "W/m2", "雲がない場合"),
            "rain": series([1000 * float(d["total_precipitation"][k, ROW, COL]) for k, s in enumerate(rain_at) if s.date() == DAY.date()], "mm", "前の1時間の雨"),
        },
        "afternoon": {
            "wind": series(uv, "m/s", "12〜17 時(UTC)の平均、x 東、y 北、地上 10 m、平らな所。shots.yaml の air.wind と同じ向きの取り方"),
            "gust": series(get("instantaneous_10m_wind_gust")[after].max(), "m/s", "同じ時間の最大の突風"),
            "temperature_sea": series(sea[after].mean(), "K", "海面に直した気温(shots.yaml の air.temperature)"),
            "density_sea": series(air[after].mean(), "kg/m3", "海面の空気の密度。湿気を含む(shots.yaml の air.density)"),
            "sun_part": series(get("surface_solar_radiation_downwards")[after].sum() / get("surface_solar_radiation_downward_clear_sky")[after].sum(), "", "晴れのときの日射に対する割合"),
            **{f"faster_{n}": entry(q, "", "estimated", "丘の上の風 ÷ 平らな所の風。低い丘を越える流れの線形の式と標高から。30 m より細かい地形と、地面近くの風の強まりは入らない") for n, q in faster.items()},
        },
        "rain_days": {
            "first": str(min(before)),
            "rain": series(list(before.values()), "mm", "1日ごとの雨、4月24日までの 61 日"),
            "sum_60": series(sum(before.values()), "mm", "その合計"),
            "sum_10": series(sum(list(before.values())[-11:-1]), "mm", "4月14〜23日"),
        },
        "soil_water": {
            f"layer_{k}": {"depth_cm": q, **series(soil[k], "m3/m3", "4月24日 12 時(UTC)、水の体積の割合"),
                           "middle_1991_2020": round(float(np.median(usual[k])), 3), "rank_1991_2020": round(float((usual[k] < soil[k]).mean()), 2)}
            for k, q in ((1, [0, 7]), (2, [7, 28]), (3, [28, 100]), (4, [100, 289]))},
        "soil_of_era5": {n: entry(q, "m3/m3", "estimated", "ECMWF の土の種類 2(medium)として知られる値。原典の表は開いていない") for n, q in (("wilting", 0.151), ("field_capacity", 0.346), ("full", 0.439))},
        "water": {
            "method": {"curve_number": entry(list(CURVE.values()), "", "estimated", "SCS の流出の曲線番号(乾いた・ふつう・湿った)。麦畑、壌土〜粘質壌土(C 群)"),
                       "manning": entry(ROUGH, "", "estimated", "草と石のある土の溝"), "seep": entry(SEEP, "mm/day", "estimated", "溝の底からしみこむ速さ"),
                       "evaporation": entry(EVAPORATE, "mm/day", "estimated", "たまった水の蒸発。4月下旬"), "local": entry(LOCAL, "", "estimated", "1つの丘に降る雨が、格子の平均を上回る倍率の上限")},
            "gullies": [{
                "place": [b["x"], b["y"]], "catchment_ha": round(b["area"] / 1e4, 1), "slope": round(b["slope"], 3), "bed_depth": round(b["deep"], 2),
                "water_1943_04_24": entry(0.0, "m", "estimated", "雨の量、流れ終わる時間、しみこみから"),
                "hollows_at_most": entry(max(b["left"], 0.0), "m", "estimated", f"雨が格子の値の {LOCAL:.0f} 倍で土が湿っていた場合に、くぼみに残る深さの上限"),
                "highest": {str(day): {"usual": round(b["then"][day, "usual"][0], 2), "most": round(b["then"][day, "most"][0], 2), "over_after_h": round(b["then"][day, "most"][1], 1)}
                            for day in events if day >= dt.date(1943, 4, 14) or day == max(before, key=before.get)},
            } for b in rows]},
        "credit": "Contains modified Copernicus Climate Change Service information 2026. Neither the European Commission nor ECMWF is responsible for any use "
                  "that may be made of the Copernicus information or data it contains.",
    }
    head = """# 1943年4月24日の Point 174 の天気、土の湿り、沢の水。terrain/weather.py が書く(手で直さない)。
# status: confirmed = 一次資料 / derived = 資料から計算 / estimated = 推定
# ERA5 は観測を取り込んだ計算(約 25 km の格子)で、その日その丘の観測ではない。当時の記録との突き合わせは docs/duet_report_2026-12-30_天気と沢の水.md
# 時刻は UTC。太陽時 15.5 時は 14.8 時(UTC)
"""

    class Flow(yaml.SafeDumper):
        pass
    Flow.add_representer(list, lambda s, q: s.represent_sequence("tag:yaml.org,2002:seq", q, flow_style=all(not isinstance(e, (dict, list)) for e in q)))
    Flow.add_representer(dict, lambda s, q: s.represent_mapping("tag:yaml.org,2002:map", q.items(), flow_style="value" in q or "usual" in q))
    text = head + yaml.dump(out, Dumper=Flow, allow_unicode=True, sort_keys=False, width=100000)
    (HERE / "weather_1943-04.yaml").write_text(text, encoding="utf-8", newline="\n")
    print(text)


if __name__ == "__main__":
    main()
