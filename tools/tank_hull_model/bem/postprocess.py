"""Turn raw/*.npz into directivity tables (tables/) and plots (plots/).

Two normalisations per source, third-octave band, observation azimuth and
elevation (hull frame: azimuth 0 = forward, 90 = left; elevation above ground):
  A  = sum_f |p_tank|^2 / sum_f |p_ground|^2   (what the tank adds on top of the
       bare rigid ground; for UE together with the ground model of tank_propagation_sound)
  B  = sum_f |p_tank|^2 / sum_f |p_free|^2     (tank + rigid ground vs free field)
Cells of A where the bare-ground reference itself is in a deep interference dip
(more than 10 dB below the incoherent sum of direct and image waves) are marked
unreliable and filled from the nearest reliable elevation in the same azimuth.
Also: dLw = change of radiated power into the upper half-space, tank vs bare ground.
"""
import glob, json
from collections import defaultdict
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
CENTRES = np.array([20, 25, 31.5, 40, 50, 63, 80, 100, 125, 160, 200, 250, 315, 400, 500])

def band_of(f):
    return float(CENTRES[np.argmin(np.abs(np.log(CENTRES / f)))])

def hemi_weights(el):
    """Trapezoid weights in elevation times cos(el) for a power integral."""
    e = np.radians(el); w = np.zeros_like(e)
    w[1:] += np.diff(e) / 2; w[:-1] += np.diff(e) / 2
    return w * np.cos(e)

def main():
    files = sorted(glob.glob(str(HERE / "raw" / "*.npz")))
    groups = defaultdict(list)
    for fn in files:
        d = np.load(fn)
        groups[(int(d["az"]), band_of(float(d["f"])))].append(fn)
    tables = {}
    for (az, band), fns in sorted(groups.items()):
        acc = None
        for fn in fns:
            d = np.load(fn)
            pt, pg, pf = (np.abs(d[k]) ** 2 for k in ("p_tank", "p_gnd", "p_free"))
            # incoherent direct + image reference (no interference)
            names = [str(x) for x in d["names"]]
            naz, nel = len(d["az_obs"]), len(d["el_obs"])
            inc = 2 * pf      # |G_direct|^2 + |G_image|^2 ~ 2|G|^2 at 100 m
            a = dict(pt=pt, pg=pg, pf=pf, inc=inc)
            acc = a if acc is None else {k: acc[k] + a[k] for k in acc}
        shp = (len(names), naz, nel)
        A = 10 * np.log10(acc["pt"] / acc["pg"]).reshape(shp)
        B = 10 * np.log10(acc["pt"] / acc["pf"]).reshape(shp)
        bad = (acc["pg"] < 0.1 * acc["inc"]).reshape(shp)
        el = np.array(d["el_obs"]); A_f = A.copy()
        for s in range(shp[0]):
            for i in range(naz):
                good = np.nonzero(~bad[s, i])[0]
                for j in np.nonzero(bad[s, i])[0]:
                    A_f[s, i, j] = A[s, i, good[np.argmin(np.abs(el[good] - el[j]))]]
        w = hemi_weights(el)[None, None, :]
        dLw = 10 * np.log10((acc["pt"].reshape(shp) * w).sum(axis=(1, 2)) /
                            (acc["pg"].reshape(shp) * w).sum(axis=(1, 2)))
        tables[(az, band)] = dict(names=names, A=A_f, A_raw=A, B=B, bad=bad, dLw=dLw,
                                  freqs=[float(np.load(f)["f"]) for f in fns], h=float(d["h"]),
                                  dofs=int(d["dofs"]), az_obs=d["az_obs"], el_obs=el,
                                  axis_x=float(d["axis_x"]))
    out = HERE / "tables"; out.mkdir(exist_ok=True)
    first = next(iter(tables.values()))
    js = {"description": __doc__, "frame": "hull: azimuth 0 = forward (+X), 90 = left (+Y); elevation from the ground; "
                                          "observation sphere R = 100 m about the turret axis",
          "az_obs_deg": first["az_obs"].tolist(), "el_obs_deg": first["el_obs"].tolist(),
          "turret_angles_deg": sorted({k[0] for k in tables}), "bands_hz": sorted({k[1] for k in tables}),
          "sources": first["names"], "axis_x_m": first["axis_x"], "data": {}}
    for (az, band), t in tables.items():
        key = f"turret{az:03d}_band{band:g}"
        js["data"][key] = {"freqs_hz": t["freqs"], "mesh_h_m": t["h"], "dofs": t["dofs"],
                           "dLw_db": dict(zip(t["names"], np.round(t["dLw"], 2).tolist())),
                           "A_db": {n: np.round(t["A"][i], 2).tolist() for i, n in enumerate(t["names"])},
                           "B_db": {n: np.round(t["B"][i], 2).tolist() for i, n in enumerate(t["names"])},
                           "A_unreliable_cells": int(t["bad"].sum())}
    (out / "directivity.json").write_text(json.dumps(js, ensure_ascii=False), encoding="utf-8")
    # compact summary table: dLw per source and band, turret 0
    bands = js["bands_hz"]; names = js["sources"]
    lines = ["source," + ",".join(f"{b:g}" for b in bands)]
    for i, n in enumerate(names):
        row = []
        for b in bands:
            t = tables.get((0, b)); row.append(f"{t['dLw'][i]:.1f}" if t else "")
        lines.append(n + "," + ",".join(row))
    (out / "dLw_turret000.csv").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("\n".join(lines))
    plot(tables)

def plot(tables):
    import matplotlib; matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    pl = HERE / "plots"; pl.mkdir(exist_ok=True)
    sel = ["exhaust_L", "fan_L_front", "sprocket_L", "track_ground_L", "muzzle", "transmission_front"]
    for az in sorted({k[0] for k in tables}):
        bands = sorted(b for a, b in tables if a == az)
        fig, axs = plt.subplots(2, 3, subplot_kw={"projection": "polar"}, figsize=(13, 8.5))
        for ax, s in zip(axs.ravel(), sel):
            for b in bands:
                t = tables[(az, b)]
                if s not in t["names"]: continue
                i = t["names"].index(s); j = list(t["el_obs"]).index(10.0)
                th = np.radians(np.append(t["az_obs"], t["az_obs"][0]))
                v = np.append(t["A"][i, :, j], t["A"][i, 0, j])
                ax.plot(th, v, label=f"{b:g} Hz")
            ax.set_title(s, fontsize=10); ax.set_theta_zero_location("N"); ax.set_ylim(-15, 10)
        axs[0, 0].legend(fontsize=7, loc="lower left", bbox_to_anchor=(-0.35, -0.1))
        fig.suptitle(f"Tiger 131: tank vs bare rigid ground (A, dB), elevation 10 deg, turret {az} deg. "
                     "Up = forward, left = left side", fontsize=10)
        fig.savefig(pl / f"directivity_A_el10_turret{az:03d}.png", dpi=110); plt.close(fig)

if __name__ == "__main__":
    main()
