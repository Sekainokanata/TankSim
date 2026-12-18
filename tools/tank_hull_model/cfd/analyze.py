"""Blast directivity of the muzzle brake from samples.npz (sample.py).

For each probe (plane, radius R, angle theta from the bore axis, 0 = forward):
arrival time, peak overpressure, positive impulse, and the energy proxy
E = integral of dp^2 dt over a window from 0.05 ms before arrival to WIN after
it (ends before the wave reflected at the outer boundary comes back).
Directivity in dB, normalised so the energy averaged over the sphere is 0 dB,
with the 3-D pattern between the two planes interpolated as
E(theta, phi) = E_h cos^2 phi + E_v sin^2 phi  (phi = 0 in the plane of the ports).
Also the axial force on the brake versus the thrust of the free jet.
Writes results/blast_directivity.json, .csv and plots."""
import json, math, sys
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
P_ATM = 1e5
WIN = 1.0e-3

def main(case):
    case = Path(case)
    d = np.load(case / "samples.npz", allow_pickle=True)
    t = d["t"]; p = d["p"] - P_ATM; meta = json.loads(str(d["meta"]))
    fl = json.load(open(case / "inflow.json", encoding="utf-8"))
    out = HERE / "results"; out.mkdir(exist_ok=True)
    res = {}
    for k, (plane, R, th) in enumerate(meta):
        x = p[:, k]
        thr = 0.02 * np.abs(x).max()
        ia = int(np.argmax(np.abs(x) > max(thr, 200)))
        ta = t[ia]
        w = (t >= ta - 5e-5) & (t <= ta + WIN)
        peak = x[w].max()
        # positive phase: from arrival until dp first falls below 0 after the peak
        ip = ia + int(np.argmax(x[ia:]))
        neg = np.nonzero(x[ip:] < 0)[0]
        iend = ip + (neg[0] if len(neg) else len(x) - ip - 1)
        Ipos = np.trapezoid(np.clip(x[ia:iend + 1], 0, None), t[ia:iend + 1])
        E = np.trapezoid(x[w] ** 2, t[w])
        complete = (t[-1] >= ta + WIN)
        res.setdefault(plane, {}).setdefault(R, {})[th] = dict(arrival_ms=ta * 1e3, peak_kpa=peak / 1e3,
                                                               impulse_pa_s=Ipos, energy_pa2s=E, complete=bool(complete))
    tables = {}
    for R in sorted({m[1] for m in meta}):
        ths = sorted(res["horizontal"][R])
        Eh = np.array([res["horizontal"][R][a]["energy_pa2s"] for a in ths])
        Ev = np.array([res["vertical"][R][a]["energy_pa2s"] for a in ths])
        th = np.radians(ths)
        mean = np.trapezoid((Eh + Ev) / 2 * np.sin(th), th) / 2
        tables[R] = dict(theta_deg=ths,
                         horizontal_db=np.round(10 * np.log10(Eh / mean), 2).tolist(),
                         vertical_db=np.round(10 * np.log10(Ev / mean), 2).tolist(),
                         peak_kpa_h=[round(res["horizontal"][R][a]["peak_kpa"], 1) for a in ths],
                         peak_kpa_v=[round(res["vertical"][R][a]["peak_kpa"], 1) for a in ths],
                         impulse_pa_s_h=[round(res["horizontal"][R][a]["impulse_pa_s"], 1) for a in ths],
                         impulse_pa_s_v=[round(res["vertical"][R][a]["impulse_pa_s"], 1) for a in ths],
                         arrival_ms_h=[round(res["horizontal"][R][a]["arrival_ms"], 3) for a in ths],
                         complete=all(res[pl][R][a]["complete"] for pl in res for a in ths))
    # forces (quarter model x4). Jet thrust of the full bore from the imposed inflow.
    Fb = d["F_brake"][:, 0] * 4
    tin = np.array(fl["t"]); pin = np.array(fl["p"]); Tin = np.array(fl["T"])
    rho = pin / (287.0 * Tin); A = fl["state"]["bore_area"]; u = 773.0
    Fjet = np.interp(t, tin, rho * u * u * A + (pin - P_ATM) * A)
    Ib = np.trapezoid(Fb, t); Ij = np.trapezoid(Fjet, t)
    force = dict(t_end_ms=float(t[-1] * 1e3), brake_impulse_ns=float(Ib), jet_impulse_ns=float(Ij),
                 brake_share_of_jet=float(Ib / Ij), peak_brake_force_kn=float(Fb.max() / 1e3))
    # values for tank_weapon_sound/params/weapon.yaml: farthest radius whose windows all
    # fit inside the run (at 1.5 m the rear/vertical waves arrive too late in a 3.5 ms run)
    Rw = max([R for R in tables if tables[R]["complete"]] or [min(tables)])
    tb = tables[Rw]
    h = np.array(tb["horizontal_db"]); v = np.array(tb["vertical_db"])
    pos = h > 0
    lobe = float(1 - np.clip(v[pos], 0, None).sum() / h[pos].sum()) if pos.any() else 0.0
    weapon_yaml = dict(directivity_theta=tb["theta_deg"], directivity_db=h.round(1).tolist(),
                       directivity_db_vertical=v.round(1).tolist(), lobe_horizontal=round(lobe, 2),
                       from_radius_m=Rw)
    js = dict(note=__doc__, weapon_yaml=weapon_yaml, case=str(case), tables_by_radius_m={str(k): v for k, v in tables.items()},
              probes=res, force=force, inflow={k: fl[k] for k in ("mdot0", "T_air0", "p_air0", "tau")} |
              {"inlet_scale": fl.get("inlet_scale"), "state": fl["state"]})
    (out / "blast_directivity.json").write_text(json.dumps(js, indent=1, default=float), encoding="utf-8")
    lines = ["radius_m,theta_deg,horizontal_db,vertical_db,peak_kpa_h,peak_kpa_v,impulse_h_pa_s,impulse_v_pa_s"]
    for R, tb in tables.items():
        for i, a in enumerate(tb["theta_deg"]):
            lines.append(f"{R},{a},{tb['horizontal_db'][i]},{tb['vertical_db'][i]},{tb['peak_kpa_h'][i]},"
                         f"{tb['peak_kpa_v'][i]},{tb['impulse_pa_s_h'][i]},{tb['impulse_pa_s_v'][i]}")
    (out / "blast_directivity.csv").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("\n".join(lines)); print(json.dumps(force, indent=1))
    plot(t, p, meta, tables, Fb, Fjet, out)

def plot(t, p, meta, tables, Fb, Fjet, out):
    import matplotlib; matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig = plt.figure(figsize=(13, 5))
    ax = fig.add_subplot(1, 3, 1, projection="polar")
    for R, tb in tables.items():
        th = np.radians(tb["theta_deg"])
        ax.plot(th, tb["horizontal_db"], label=f"horizontal (ports) R={R} m")
        ax.plot(th, tb["vertical_db"], "--", label=f"vertical R={R} m")
    ax.set_theta_zero_location("N"); ax.set_thetamax(180); ax.set_title("energy directivity dB (0 = forward)", fontsize=9)
    ax.legend(fontsize=7, loc="lower left", bbox_to_anchor=(-0.2, -0.25))
    ax2 = fig.add_subplot(1, 3, 2)
    for k, (pl, R, th) in enumerate(meta):
        if R == 1.0 and pl == "horizontal" and th % 45 == 0:
            ax2.plot(t * 1e3, p[:, k] / 1e3, label=f"{th} deg")
    ax2.set_xlabel("ms"); ax2.set_ylabel("overpressure kPa"); ax2.set_title("R = 1 m, port plane", fontsize=9); ax2.legend(fontsize=7)
    ax3 = fig.add_subplot(1, 3, 3)
    ax3.plot(t * 1e3, Fb / 1e3, label="axial force on brake (+ = forward)")
    ax3.plot(t * 1e3, Fjet / 1e3, label="thrust of the free jet")
    ax3.set_xlabel("ms"); ax3.set_ylabel("kN"); ax3.legend(fontsize=7)
    fig.tight_layout(); fig.savefig(out / "blast_directivity.png", dpi=110); plt.close(fig)

if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "/home/user/cfd_mb")
