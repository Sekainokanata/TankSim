"""Blast directivity at 5-6 m (2-3 r*) and brake efficiency, 2026-12-17.

far case  : large coarse domain (probes to 6 m; inflow cut after 3 ms, see README)
fine cases: small 1.25 cm runs of the baffle-angle sweep (force on the brake, R = 1 m table)

Per probe: arrival, peak, positive impulse, energy proxy E = int dp^2 dt from 0.05 ms before
arrival to WIN(R) after it. Directivity normalised to 0 dB sphere mean with
E(theta, phi) = E_h cos^2 phi + E_v sin^2 phi.
weapon.yaml values: mean of the normalised energies at the radii in FROM_R.
Efficiency: brake impulse / free-jet impulse ratio from the late part of the fine run,
applied to the gas after-effect momentum J_GAS; recoil energy share = 1 - ((P - I_b)/P)^2.
Usage: python analyze2.py FAR_CASE FINE_CASE[:label] ... --out DIR"""
import argparse, json
from pathlib import Path
import numpy as np

P_ATM = 1e5
FROM_R = (5.0, 5.5, 6.0)
P_PROJ, J_GAS = 7885.0, 3090.0          # N s (projectile 10.2 kg x 773 m/s; gas after-effect, fix request 6)
P_TOT = P_PROJ + J_GAS


def win(R):
    return 1.0e-3 if R <= 1.5 else 1.5e-3


def probe_table(case):
    d = np.load(Path(case) / "samples.npz", allow_pickle=True)
    t = d["t"]; p = d["p"] - P_ATM; meta = json.loads(str(d["meta"]))
    res = {}
    for k, (plane, R, th) in enumerate(meta):
        x = p[:, k]
        ia = int(np.argmax(np.abs(x) > max(0.02 * np.abs(x).max(), 200)))
        ta = t[ia]; w = (t >= ta - 5e-5) & (t <= ta + win(R))
        ip = ia + int(np.argmax(x[ia:])); neg = np.nonzero(x[ip:] < 0)[0]
        iend = ip + (neg[0] if len(neg) else len(x) - ip - 1)
        res.setdefault(plane, {}).setdefault(R, {})[th] = dict(
            arrival_ms=ta * 1e3, peak_kpa=x[w].max() / 1e3,
            impulse_pa_s=np.trapezoid(np.clip(x[ia:iend + 1], 0, None), t[ia:iend + 1]),
            energy_pa2s=np.trapezoid(x[w] ** 2, t[w]), complete=bool(t[-1] >= ta + win(R) and ia > 0))
    tables = {}
    for R in sorted({m[1] for m in meta}):
        ths = sorted(res["horizontal"][R])
        Eh = np.array([res["horizontal"][R][a]["energy_pa2s"] for a in ths])
        Ev = np.array([res["vertical"][R][a]["energy_pa2s"] for a in ths])
        th = np.radians(ths); mean = np.trapezoid((Eh + Ev) / 2 * np.sin(th), th) / 2
        g = lambda pl, key, r=1: [round(res[pl][R][a][key], r) for a in ths]
        tables[R] = dict(theta_deg=ths, horizontal_db=np.round(10 * np.log10(Eh / mean), 2).tolist(),
                         vertical_db=np.round(10 * np.log10(Ev / mean), 2).tolist(),
                         peak_kpa_h=g("horizontal", "peak_kpa"), peak_kpa_v=g("vertical", "peak_kpa"),
                         impulse_pa_s_h=g("horizontal", "impulse_pa_s"), impulse_pa_s_v=g("vertical", "impulse_pa_s"),
                         arrival_ms_h=g("horizontal", "arrival_ms", 3), arrival_ms_v=g("vertical", "arrival_ms", 3),
                         mean_energy_pa2s=float(mean),
                         complete=all(res[pl][R][a]["complete"] for pl in res for a in ths))
    return tables, res, d


def efficiency(case):
    d = np.load(Path(case) / "samples.npz"); fl = json.load(open(Path(case) / "inflow.json", encoding="utf-8"))
    t = d["t"]; Fb = d["F_brake"][:, 0] * 4
    tin = np.array(fl["t"]); pin = np.array(fl["p"]); Tin = np.array(fl["T"]); A = fl["state"]["bore_area"]
    Fj = np.interp(t, tin, pin / (287.0 * Tin) * 773.0 ** 2 * A + (pin - P_ATM) * A)
    late = t > t[-1] - 1.0e-3
    r_win = np.trapezoid(Fb, t) / np.trapezoid(Fj, t)
    r_late = np.trapezoid(Fb[late], t[late]) / np.trapezoid(Fj[late], t[late])
    Ib = r_late * J_GAS
    return dict(t_end_ms=round(float(t[-1]) * 1e3, 3), brake_impulse_ns=round(float(np.trapezoid(Fb, t))),
                jet_impulse_ns=round(float(np.trapezoid(Fj, t))), ratio_whole_window=round(float(r_win), 3),
                ratio_last_1ms=round(float(r_late), 3), brake_impulse_full_ns=round(float(Ib)),
                momentum_share=round(float(Ib / P_TOT), 3), energy_share=round(float(1 - ((P_TOT - Ib) / P_TOT) ** 2), 3),
                peak_brake_force_kn=round(float(Fb.max()) / 1e3))


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("far"); ap.add_argument("fine", nargs="+"); ap.add_argument("--out", required=True)
    ap.add_argument("--from-r", type=float, nargs="+", default=FROM_R)
    a = ap.parse_args(); out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    tf, resf, df = probe_table(a.far)
    fine = {}
    for spec in a.fine:
        c, _, lab = spec.partition(":"); lab = lab or Path(c).name
        tb, _, _ = probe_table(c)
        fine[lab] = dict(efficiency=efficiency(c), table_R1=tb.get(1.0))
    rs = [R for R in a.from_r if R in tf and tf[R]["complete"]]
    E = lambda R, pl: 10 ** (np.array(tf[R][pl + "_db"]) / 10)
    h = 10 * np.log10(np.mean([E(R, "horizontal") for R in rs], axis=0)); v = 10 * np.log10(np.mean([E(R, "vertical") for R in rs], axis=0))
    pos = h > 0
    lobe = float(1 - np.clip(v[pos], 0, None).sum() / h[pos].sum()) if pos.any() else 0.0
    weapon_yaml = dict(directivity_theta=tf[rs[0]]["theta_deg"], directivity_db=h.round(1).tolist(),
                       directivity_db_vertical=v.round(1).tolist(), lobe_horizontal=round(lobe, 2), from_radius_m=rs)
    js = dict(note=__doc__, weapon_yaml=weapon_yaml, far_case=a.far, far_tables_by_radius_m={str(k): v for k, v in tf.items()},
              fine_cases=fine, probes_far=resf)
    (out / "blast_directivity.json").write_text(json.dumps(js, indent=1, default=float, ensure_ascii=False), encoding="utf-8")
    lines = ["radius_m,theta_deg,horizontal_db,vertical_db,peak_kpa_h,peak_kpa_v,impulse_h_pa_s,impulse_v_pa_s,arrival_ms_h"]
    for R, tb in tf.items():
        for i, th in enumerate(tb["theta_deg"]):
            lines.append(f"{R},{th},{tb['horizontal_db'][i]},{tb['vertical_db'][i]},{tb['peak_kpa_h'][i]},{tb['peak_kpa_v'][i]},"
                         f"{tb['impulse_pa_s_h'][i]},{tb['impulse_pa_s_v'][i]},{tb['arrival_ms_h'][i]}")
    (out / "blast_directivity.csv").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(json.dumps(weapon_yaml)); print(json.dumps({k: v["efficiency"] for k, v in fine.items()}, indent=1))
    for R, tb in tf.items():
        print(R, tb["complete"], tb["horizontal_db"], tb["vertical_db"])
    plot(tf, fine, df, out)


def plot(tf, fine, df, out):
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    fig = plt.figure(figsize=(14, 5))
    ax = fig.add_subplot(1, 3, 1, projection="polar")
    for R, tb in tf.items():
        if R in (1.0, 3.0, 5.0, 6.0):
            th = np.radians(tb["theta_deg"]); ax.plot(th, tb["horizontal_db"], label=f"h R={R}"); ax.plot(th, tb["vertical_db"], "--", label=f"v R={R}")
    ax.set_theta_zero_location("N"); ax.set_thetamax(180); ax.set_title("energy directivity dB, coarse far run (0 = forward)", fontsize=9)
    ax.legend(fontsize=7, loc="lower left", bbox_to_anchor=(-0.25, -0.3))
    ax2 = fig.add_subplot(1, 3, 2)
    if 1.0 in tf:
        th = tf[1.0]["theta_deg"]; ax2.plot(th, tf[1.0]["horizontal_db"], "k-", label="R=1 coarse 2 cm, h"); ax2.plot(th, tf[1.0]["vertical_db"], "k--", label="R=1 coarse, v")
    for lab, f in fine.items():
        if f["table_R1"]:
            ax2.plot(th, f["table_R1"]["horizontal_db"], label=f"R=1 fine 1.25 cm {lab}, h")
    ax2.set_xlabel("theta deg"); ax2.set_ylabel("dB"); ax2.set_title("mesh check at R = 1 m", fontsize=9); ax2.legend(fontsize=7)
    ax3 = fig.add_subplot(1, 3, 3)
    t = df["t"]; meta = json.loads(str(df["meta"]))
    for k, (pl, R, thh) in enumerate(meta):
        if R == 5.0 and pl == "horizontal" and thh % 45 == 0:
            ax3.plot(t * 1e3, (df["p"][:, k] - P_ATM) / 1e3, label=f"R=5 m {thh} deg")
    ax3.set_xlabel("ms"); ax3.set_ylabel("overpressure kPa"); ax3.legend(fontsize=7)
    fig.tight_layout(); fig.savefig(out / "blast_directivity.png", dpi=110); plt.close(fig)


if __name__ == "__main__":
    main()
