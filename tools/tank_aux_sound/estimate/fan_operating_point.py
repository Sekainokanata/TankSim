"""Checks of the cooling-fan operating point used in params/auxiliary.yaml.
Run: python3 estimate/fan_operating_point.py (prints a table for the work log)."""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from auxsound.params import P, RHO, C_AIR  # noqa: E402

D, nu, B = P("fan", "diameter"), P("fan", "hub_ratio"), P("fan", "blades")
A_ann = math.pi / 4 * D * D * (1 - nu * nu)
i1 = P("fan", "ratio_shaft_to_main") * P("fan", "ratio_main_to_fan")
print(f"fan/engine ratio: stage1 {i1:.4f}, stage2 {i1 * 1.5:.4f}")
print(f"at engine 3000 rpm: {3000 * i1:.0f} / {4500 * i1:.0f} rpm (D 656/21: 3580 / 5380)")
print(f"D 656/23 2800 / 4000 rpm -> engine {2800 / i1:.0f} / {4000 / (1.5 * i1):.0f} rpm")

heat = 480e3 + 60e3          # coolant + oil, W (estimate)
dT = 32.0
m = heat / (1005 * dT)
Q_tot = m / RHO
print(f"before 2027-01-01, from the heat: {heat / 1e3:.0f} kW, air {m:.1f} kg/s = {Q_tot:.1f} m3/s total, {Q_tot / 4:.2f} m3/s per fan; "
      f"now {P('fan', 'ref_flow')} m3/s (cad/tiger_cad/engine_heat.py fan_point)")
n = P("fan", "ref_fan_rpm") / 60
U = math.pi * D * n
Q, dp, eta = P("fan", "ref_flow"), P("fan", "ref_dp"), P("fan", "efficiency")
print(f"tip speed {U:.1f} m/s (Mach {U / C_AIR:.3f}), axial {Q / A_ann:.1f} m/s, phi {Q / A_ann / U:.3f}, "
      f"psi(rho U^2) {dp / (RHO * U * U):.3f}")
Pw = Q * dp / eta
print(f"shaft power per fan {Pw / 1e3:.1f} kW, 4 fans {4 * Pw / 1e3:.1f} kW at stage 1 / 3000 rpm; "
      f"stage 2 x{1.5 ** 3:.3f} -> {4 * Pw * 3.375 / 1e3:.0f} kW")
Lw = P("fan", "Lws") + 10 * math.log10(Q) + 20 * math.log10(dp)
print(f"broadband Lw per fan {Lw:.1f} dB; 4 fans {Lw + 6:.1f} dB; at 800 rpm {Lw + 50 * math.log10(800 / 3000):.1f} dB")
BPF = B * n
print(f"BPF stage1: 800 rpm {B * 800 * i1 / 60:.0f} Hz, 2000 rpm {B * 2000 * i1 / 60:.0f} Hz, 3000 rpm {BPF:.0f} Hz")
T = dp * A_ann
s = P("fan", "distortion")
for k in range(1, 4):
    pk = k * B * 2 * math.pi * n * T * s[k - 1] / (4 * math.pi * C_AIR)
    print(f"  tone k={k}: {pk:.2f} Pa at 1 m = {20 * math.log10(pk / math.sqrt(2) / 2e-5):.1f} dB")
Vg = Q / P("fan", "grille_open_area")
Lg = 10 * math.log10(P("fan", "grille_open_area")) + 60 * math.log10(Vg) + P("fan", "grille_K")
print(f"grille: V {Vg:.1f} m/s, Lw {Lg:.1f} dB, Strouhal peak {0.2 * Vg / P('fan', 'grille_bar'):.0f} Hz")
Tq = Pw / (2 * math.pi * n)
print(f"aero torque per fan {Tq:.1f} N m (stage1 3000 rpm), stage2 {Tq * 2.25:.1f} N m")
J = P("fan", "inertia")
k = Tq / (2 * math.pi * n) ** 2
print(f"coast-down from {2 * math.pi * n:.0f} rad/s: half speed after {J / (k * 2 * math.pi * n):.2f} s")
