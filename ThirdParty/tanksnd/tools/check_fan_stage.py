"""Cooling fan stage and clutch switched while running (review v4, 2026-12-18; 2027-01-01): C++ vs Python and fan physics.

    python3 tools/check_fan_stage.py path/to/tanksnd_render

1. Drivetrain (auxiliaries' crank torque): scene 05_idle_neutral, fan stage 1 -> 2 at 4.0 s.
   C++ (tanksnd_render drivetrain --fan-switch 4.0 2) vs the Python chain run live with
   Script.fan_stage = [(4.0, 2)] (dtsound/sequence.py, Chain.set_fan_stage). Engine speed trace
   (every 1 ms) and T_eng must match as a literal port (relative 1e-5). Reports the step of
   T_eng held by the governor against (Kf2 - Kf1) w^2.
2. Fans (aux sound): fan_stage1_high (2500 rpm) switched 1 -> 2 at 2.0 s, and fan_stage2_high
   switched 2 -> 1 at 2.0 s. Each side's slip clutch must slip after the switch (slip power > 0),
   lock again at the new drive speed (engine x flange x I_TAIL, within 0.5 %), and the fan
   outlet level over 4.5-6 s must be within 1.0 dB of the scene run in the new stage from the
   start (the outlet noise is random: same seed, other history).
3. Drivetrain with the fans' clutch out from 2.0 to 6.0 s (--fans, Script.fans), the stage changed to 2
   meanwhile, and idling: the same comparison as 1. (The fans themselves: compare_aux.py, fan_clutch_off_on.)
Exit code 1 if anything is outside its tolerance.
"""
import json
import math
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np
from pyroot import PY_ROOT  # noqa: E402

ROOT = PY_ROOT
sys.path.insert(0, str(ROOT / "tank_drivetrain_sound"))
from dtsound import chain as CH  # noqa: E402
from dtsound import scenarios as SC  # noqa: E402
from dtsound import sequence as SQ  # noqa: E402

HERE = Path(__file__).resolve().parents[1]
FS = 48000
TR_STEP = 48
REL_TOL = 1e-5
SPEED_TOL = 0.005
LEVEL_TOL_DB = 1.0


def run(exe, *args):
    r = subprocess.run([exe, *args, "--data", str(HERE / "data")], capture_output=True, text=True)
    if r.returncode:
        raise RuntimeError(r.stderr[-400:] or r.stdout[-400:])
    return r.stdout


def f32(d, name):
    return np.fromfile(Path(d) / name, np.float32).astype(float)


def drivetrain(exe):
    bad = 0
    t_sw = 4.0
    sc = dict(SC.SCENARIOS["05_idle_neutral"])
    pre = sc.pop("pre")
    sc.pop("note")
    script = SC.shifted(pre, **sc)
    script.fan_stage = [(t_sw, 2)]
    tr, _ = SQ.simulate(script)
    with tempfile.TemporaryDirectory() as d:
        run(exe, "drivetrain", "05_idle_neutral", "--raw", d, "--fan-switch", str(t_sw), "2")
        w_c = f32(d, "trace_w0.f32")
        T_c = f32(d, "v1_T_eng.f32")
    w_p = tr["w0"][::TR_STEP][:len(w_c)]
    T_p = tr["T_eng"][:len(T_c)]
    ew = float(np.max(np.abs(w_c[:len(w_p)] - w_p)) / max(np.max(np.abs(w_p)), 1e-9))
    eT = float(np.max(np.abs(T_c[:len(T_p)] - T_p)) / max(np.max(np.abs(T_p)), 1e-9))
    ok = ew <= REL_TOL and eT <= REL_TOL
    bad += not ok
    kf = [CH.aux_load_coeffs(fan_stage=s)[0] for s in (1, 2)]
    a, b = int(3.0 * FS), int(t_sw * FS)
    c, e = int((t_sw + 4.0) * FS), int((t_sw + 5.0) * FS)
    om = float(np.mean(tr["w0"][c:e]))
    dT = float(np.mean(T_c[c:e]) - np.mean(T_c[a:b]))
    print(f"drivetrain 05_idle_neutral, stage 1 -> 2 at {t_sw} s: max relative difference C++ vs Python "
          f"engine speed {ew:.2e}, T_eng {eT:.2e} (tol {REL_TOL:g})  {'ok' if ok else 'FAIL'}")
    print(f"  Kf {kf[0]:.6g} -> {kf[1]:.6g} N m s^2 (x {kf[1] / kf[0]:.3f});"
          f" T_eng {np.mean(T_c[a:b]):.1f} -> {np.mean(T_c[c:e]):.1f} N m ({dT:+.1f}),"
          f" (Kf2 - Kf1) w^2 at {om * 60 / (2 * math.pi):.0f} rpm = {(kf[1] - kf[0]) * om * om:.1f} N m;"
          f" engine {np.mean(tr['w0'][a:b]) * 60 / (2 * math.pi):.1f} -> {om * 60 / (2 * math.pi):.1f} rpm")
    return bad


def clutch(exe):
    sc = dict(SC.SCENARIOS["05_idle_neutral"])
    pre = sc.pop("pre")
    sc.pop("note")
    script = SC.shifted(pre, **sc)
    script.fans, script.fan_stage = [(2.0, 0), (6.0, 1)], [(5.0, 2)]
    tr, _ = SQ.simulate(script)
    with tempfile.TemporaryDirectory() as d:
        run(exe, "drivetrain", "05_idle_neutral", "--raw", d, "--fans", "2.0", "0", "6.0", "1", "--fan-switch", "5.0", "2")
        w_c, T_c = f32(d, "trace_w0.f32"), f32(d, "v1_T_eng.f32")
    w_p, T_p = tr["w0"][::TR_STEP][:len(w_c)], tr["T_eng"][:len(T_c)]
    e = [float(np.max(np.abs(c[:len(p)] - p)) / np.max(np.abs(p))) for c, p in ((w_c, w_p), (T_c, T_p))]
    mean = [float(np.mean(T_c[int(a * FS):int(b * FS)])) for a, b in ((1, 2), (4, 5), (len(T_c) / FS - 1, len(T_c) / FS))]
    ok = max(e) <= REL_TOL and mean[0] - mean[1] > 4
    print(f"drivetrain 05_idle_neutral, clutch of the fans out 2.0 to 6.0 s, stage 2 from 5.0 s: max relative difference C++ vs Python "
          f"engine speed {e[0]:.2e}, T_eng {e[1]:.2e} (tol {REL_TOL:g}); T_eng {mean[0]:.1f} in, {mean[1]:.1f} out, "
          f"{mean[2]:.1f} N m in again in stage 2  {'ok' if ok else 'FAIL'}")
    return 0 if ok else 1


def outlet_db(d, t0, t1):
    x = f32(d, "fan1_outlet.f32")[int(t0 * FS):int(t1 * FS)]
    return 10 * math.log10(float(np.mean(x * x)) / 4e-10)


def fans(exe):
    bad = 0
    aux = json.loads((HERE / "data" / "auxiliary.json").read_text(encoding="utf-8"))
    fan = aux["fan"]
    i_tail = float(fan["i_tail"])
    sys.path.insert(0, str(ROOT / "tank_aux_sound"))
    from auxsound.params import P as AP
    flange = AP("fan", "ratio_flange")
    t_sw = 2.0
    for scene, s_from, s_to, ref in (("fan_stage1_high", 1, 2, "fan_stage2_high"),
                                     ("fan_stage2_high", 2, 1, "fan_stage1_high")):
        rpm = float(aux["scenes"][scene]["rpm"][1][0])
        we = rpm * 2 * math.pi / 60
        with tempfile.TemporaryDirectory() as d, tempfile.TemporaryDirectory() as d2:
            run(exe, "aux", scene, "--raw", d, "--fan-switch", str(t_sw), str(s_to))
            run(exe, "aux", ref, "--raw", d2)
            w0 = f32(d, "trace_side_w0.f32")
            w1 = f32(d, "trace_side_w1.f32")
            sl = f32(d, "trace_slip0.f32") + f32(d, "trace_slip1.f32")
            L, Lr = outlet_db(d, 4.5, 6.0), outlet_db(d2, 4.5, 6.0)
        ks = int(t_sw * FS / TR_STEP)
        w_new_calc = we * flange[s_to - 1] * i_tail
        locked = np.nonzero(sl[ks:] == 0.0)[0]
        slipped = float(np.max(sl[ks:]))
        # first sample after the switch from which the clutch stays locked
        nz = np.nonzero(sl[ks:] > 0.0)[0]
        t_lock = (ks + (nz[-1] + 1 if len(nz) else 0)) * TR_STEP / FS
        e_speed = max(abs(float(w0[-1]) - w_new_calc), abs(float(w1[-1]) - w_new_calc)) / w_new_calc
        ok = slipped > 0.0 and len(locked) > 0 and t_lock < 5.5 and e_speed <= SPEED_TOL \
            and abs(L - Lr) <= LEVEL_TOL_DB
        bad += not ok
        print(f"fans {scene} {s_from} -> {s_to} at {t_sw} s ({rpm:.0f} rpm): side speed {w0[ks - 1]:.1f} -> "
              f"{w0[-1]:.1f} rad/s (new drive speed {w_new_calc:.1f}, {e_speed * 100:.2f} %), slip power peak "
              f"{slipped:.0f} W, locked again from {t_lock:.2f} s; fan1 outlet 4.5-6 s {L:.1f} dB vs "
              f"{ref} {Lr:.1f} dB ({L - Lr:+.2f}, tol {LEVEL_TOL_DB})  {'ok' if ok else 'FAIL'}")
    return bad


def main():
    exe = sys.argv[1]
    bad = drivetrain(exe) + clutch(exe) + fans(exe)
    print("outside tolerance:", bad)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
