"""Physical consistency checks. Run from tank_weapon_sound/: python3 scripts/verify.py
Writes out/verify_report.json and prints a summary. Exit code 1 if a check fails."""
import json
import math
import sys
from pathlib import Path

import numpy as np
from scipy.io import wavfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from wsound import blast, gunmech, modal, shock                  # noqa: E402
from wsound.dsp import ground_q, iso9613_alpha                   # noqa: E402
from wsound.params import C_AIR, P, ROOT                         # noqa: E402

rep, fails = {}, []


def check(name, ok, detail):
    rep[name] = {"ok": bool(ok), "detail": detail}
    if not ok:
        fails.append(name)


# 1 energy budget closes
for a in ["Pzgr39", "Pzgr40", "Sprgr", "Gr39HL"]:
    e = blast.energy_budget(a)
    s = e["E_projectile"] + e["E_heat"] + e["E_rest"]
    check(f"energy_{a}", abs(s - e["E_chem"]) < 1.0 and e["E_blast"] > 0,
          {k: round(v / 1e6, 3) for k, v in e.items() if k != "r_star_doc"} | {"r_star_doc_m": round(e["r_star_doc"], 2),
                                                                             "r_handoff_m": round(blast.handoff_radius(e["E_blast"]), 1)})

# 2 Kinney-Graham: monotone, 1/r beyond hand-off, duration bounded
E = blast.energy_budget("Pzgr39")["E_blast"]
rs = [3.2, 10, 25, 50, 100, 300, 1000]
pk = [blast.blast_params(r, E)[0] for r in rs]
check("blast_monotone", all(np.diff(pk) < 0), {f"{r} m": f"{p:.0f} Pa ({20*math.log10(p/2e-5):.1f} dB)" for r, p in zip(rs, pk)})
r_h = blast.handoff_radius(E)
P_h, T_h, _ = blast.blast_params(r_h, E)
P_2, T_2, _ = blast.blast_params(2 * r_h, E)
S2 = blast.stretch_factor(2 * r_h, r_h, P("blast", "handoff_overpressure") * 101325.0, T_h) \
    if P("blast", "weak_shock_stretch") else 1.0
imp_ratio = (P_2 * T_2) / (P_h * T_h)
check("blast_handoff_1_over_r_with_stretch", abs(P_2 * 2 * S2 - P_h) / P_h < 0.02 and abs(imp_ratio - 0.5) < 0.02,
      {"r_h": round(r_h, 1), "S(2r_h)": round(S2, 3), "T_h_ms": round(T_h * 1e3, 2), "T_2rh_ms": round(T_2 * 1e3, 2),
       "impulse_ratio_2rh": round(imp_ratio, 3), "note": "正の力積 P*T は 1/r のまま、長さだけ伸びる"})
from wsound import muzzle_jet  # noqa: E402
bd = muzzle_jet.blowdown("Pzgr39")
sig, _ = muzzle_jet.source_signal("Pzgr39", int(0.3 * 48000), 0.0)
E_sig = float(np.sum(sig ** 2) / 48000 * 4 * math.pi / (1.204 * C_AIR))
E_bd = float(np.trapezoid(bd["Wa"], bd["t"]))
check("muzzle_jet_energy", 0.5 < E_sig / E_bd < 1.5 and 0.03 < bd["t"][-1] < 0.3 and E_bd < 0.02 * E * 1e6,
      {"E_acoustic_kJ": round(E_bd / 1e3, 1), "E_signal_kJ": round(E_sig / 1e3, 1), "blowdown_ms": round(bd["t"][-1] * 1e3, 1),
       "fp0_hz": round(float(bd["fp"][0])), "note": "噴出音の音響エネルギーは爆風エネルギー(MJ)の 2% 未満、継続 30〜300 ms"})
ta = blast.arrival_time(3.35, E)
check("blast_front_faster_than_sound_near", ta < 3.35 / C_AIR, {"t_3.35m_ms": round(ta * 1e3, 2), "acoustic_ms": round(3.35 / C_AIR * 1e3, 2)})

# 3 ballistics and shock
tr = shock.trajectory_for("Pzgr39", P("positions", "muzzle"), [1, 0, 0])
i1 = int(np.argmin(np.abs(tr.x[:, 0] - (P("positions", "muzzle")[0] + 1000))))
v1 = float(tr.speed[i1])
check("pzgr39_v_1km", 650 < v1 < 740, {"v_1km": round(v1, 1), "note": "史料の残速(1000 m で約 700 m/s 前後)と同程度か"})
MZv = P("positions", "muzzle")
a = shock.arrival(tr, [MZv[0] + 93.95, MZv[1] + 34.0, 1.6])   # 砲口から 100 m・20° 付近(2026-12-17 砲口基準に)
dp, T = shock.whitham(a["M"], a["b"], 0.088, P("ammo", "Pzgr39")["length"]["value"])
check("shock_before_blast_forward", a["t_arr"] < blast.arrival_time(100, E), {"shock_s": round(a["t_arr"], 4), "dp": round(dp), "T_ms": round(T * 1e3, 2)})
check("no_shock_behind_muzzle", shock.arrival(tr, [MZv[0] - 10.0, MZv[1] + 20.0, 1.6]) is None, {})
tm = shock.fly(P("positions", "coax_muzzle"), [1, 0, 0], P("mg34", "v0"), P("mg34", "bullet_mass"), P("mg34", "bullet_d"),
               P("mg34", "bullet_length"), 1.0, t_max=2.0)
am = shock.arrival(tm, [P("positions", "coax_muzzle")[0] + 100, P("positions", "coax_muzzle")[1] + 10, P("positions", "coax_muzzle")[2]])
dpm, Tm = shock.whitham(am["M"], am["b"], P("mg34", "bullet_d"), P("mg34", "bullet_length"))
check("mg_bullet_crack_10m", 100 < dpm < 400 and 0.15e-3 < Tm < 0.5e-3,
      {"dp_pa": round(dpm), "T_ms": round(Tm * 1e3, 3), "note": "小銃弾の 10 m の衝撃波は 100〜300 Pa、0.2〜0.4 ms 程度(文献の傾向)"})

# 4 recoil
rc = gunmech.recoil_sim("Pzgr39")
check("recoil_stroke", 0.5 < rc["max_x"] < 0.7 and 0.12 < rc["t_recoil_end"] < 0.3 and rc["t_battery"] is not None,
      {"stroke_m": round(rc["max_x"], 3), "recoil_s": round(rc["t_recoil_end"], 3), "battery_s": round(rc["t_battery"], 3),
       "v_free_ms": round(rc["I_free"] / P("gun", "recoil_mass"), 2), "v_after_brake_ms": round(rc["v_recoil"], 2),
       "buffer_kN": round(rc["F_buffer_const"] / 1e3, 1), "recup0_kN": round(rc["F_rec0"] / 1e3, 2)})

# 5 modal frequencies in sensible ranges
cf = modal.shell_modes(P("gun", "case_radius"), P("gun", "case_wall"), P("gun", "case_length"))[0]
check("case_shell_modes", 300 < cf.min() < 1500, {"first_hz": [round(x) for x in np.sort(cf)[:6]]})
bf = modal.tube_beam_modes(P("gun", "tube_length"), 0.10, 0.044)[0]
check("barrel_bending", 3 < bf[0] < 15, {"hz": [round(x, 1) for x in bf[:6]]})

# 6 air absorption, ground
al = iso9613_alpha(np.array([100, 1000, 4000, 8000.0])) * 1000
check("iso9613", 0.1 < al[0] < 0.6 and 3 < al[1] < 6 and 20 < al[2] < 40, {"dB_per_km": [round(x, 2) for x in al]})
q = np.abs(ground_q(np.array([50.0, 4000.0]), 0.004, 1000.0))
check("ground_wave_grazing", q[0] > 0.9, {"|Q| 50 Hz, 4 kHz at grazing": [round(x, 2) for x in q]})

# 7 WAVs: no clipping, no NaN
wavs = sorted((ROOT / "out").glob("*.wav"))
bad = []
for w in wavs:
    fs, x = wavfile.read(w)
    if fs != 48000 or np.abs(x).max() >= 32767 or not np.isfinite(x).all():
        bad.append(w.name)
check("wav_files", len(wavs) > 0 and not bad, {"n": len(wavs), "bad": bad})

(ROOT / "out" / "verify_report.json").write_text(json.dumps(rep, ensure_ascii=False, indent=1), encoding="utf-8")
for k, v in rep.items():
    print(("OK  " if v["ok"] else "NG  ") + k, json.dumps(v["detail"], ensure_ascii=False)[:230])
print("failed:", fails)
sys.exit(1 if fails else 0)
