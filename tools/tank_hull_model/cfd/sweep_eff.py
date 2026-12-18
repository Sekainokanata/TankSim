"""Baffle-angle sweep: brake impulse vs free-jet thrust -> recoil energy share (2026-12-17)."""
import json, sys
import numpy as np
P_ATM = 101325.0
P_TOTAL = 10980.0            # N s: projectile 7,885 + gas ~3,090 (free recoil momentum)
rows = []
for case in sys.argv[1:]:
    d = np.load(f"{case}/samples.npz"); fl = json.load(open(f"{case}/inflow.json", encoding="utf-8"))
    t = d["t"]; Fb = d["F_brake"][:, 0] * 4
    tin = np.array(fl["t"]); pin = np.array(fl["p"]); Tin = np.array(fl["T"])
    A = fl["state"]["bore_area"]; rho = pin / (287.0 * Tin); u = 773.0
    Fj_in = rho * u * u * A + (pin - P_ATM) * A
    Fjet = np.interp(t, tin, Fj_in)
    # whole outflow: the table is p0 exp(-t/tau) at constant T, so extend it analytically to 12 tau
    te = np.linspace(0, 12 * fl["tau"], 4000); pe = fl["p_air0"] * np.exp(-te / fl["tau"]); Te = fl["T_air0"] * (pe / fl["p_air0"]) ** (0.4 / 1.4); re_ = pe / (287.0 * Te)
    Ij_all = np.trapezoid(np.maximum(re_ * u * u * A + (pe - P_ATM) * A, 0.0), te)
    Ib = np.trapezoid(Fb, t); Ij = np.trapezoid(Fjet, t)
    late = t > max(1.5e-3, t[-1] - 1.0e-3) if t[-1] > 2.2e-3 else t > 0.6 * t[-1]
    r_late = np.trapezoid(Fb[late], t[late]) / np.trapezoid(Fjet[late], t[late]) if late.sum() > 3 else np.nan
    Ib_tot = Ib + r_late * (Ij_all - Ij)
    share = 1 - ((P_TOTAL - Ib_tot) / P_TOTAL) ** 2
    rows.append(dict(case=case, t_end_ms=round(t[-1] * 1e3, 3), Ib=round(Ib), Ij=round(Ij), ratio_window=round(Ib / Ij, 3),
                     ratio_late=round(r_late, 3), Ijet_total=round(Ij_all), Ib_total=round(Ib_tot),
                     momentum_share=round(Ib_tot / P_TOTAL, 3), energy_share=round(share, 3), Fb_peak_kN=round(Fb.max() / 1e3)))
for r in rows: print(json.dumps(r))
