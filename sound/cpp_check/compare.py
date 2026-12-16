"""Build the standalone C++ renderer and compare it with the Python model.

    python sound/cpp_check/compare.py            # 800 rpm idle and 2000 rpm load 0.5, 1 s each
    python sound/cpp_check/compare.py --wav      # also write C++ WAVs, including a 800 -> 2500 rpm ramp

Needs MSVC (vcvars64.bat; set VCVARS if it is not in the default place).
"""
from __future__ import annotations

import argparse
import math
import os
import struct
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import engine_sound as es  # noqa: E402

SRC = es.ROOT / "UE" / "TankSim" / "Source" / "TankSim" / "EngineSound"
BUILD = es.OUT / "cpp_check"
EXE = BUILD / "hl230_check.exe"
VCVARS = os.environ.get("VCVARS", r"C:\Visual Studio Data\VC\Auxiliary\Build\vcvars64.bat")


def build():
    BUILD.mkdir(parents=True, exist_ok=True)
    bat = BUILD / "build.bat"
    bat.write_text(
        "@echo off\r\n"
        f'call "{VCVARS}" >nul\r\n'
        f'cl /nologo /O2 /EHsc /std:c++17 /fp:precise /W4 /I"{SRC}" "{HERE / "main.cpp"}" '
        f'"{SRC / "HL230ExhaustModel.cpp"}" "{SRC / "HL230SoundParams.cpp"}" '
        f'/Fo"{BUILD}\\\\" /Fe"{EXE}"\r\n', encoding="mbcs")
    r = subprocess.run(["cmd", "/c", str(bat)], capture_output=True, text=True, encoding="mbcs")
    if r.returncode != 0:
        print(r.stdout, r.stderr)
        raise SystemExit("C++ build failed")
    warn = [l for l in r.stdout.splitlines() if "warning" in l]
    if warn:
        print("\n".join(warn))


def run_cpp(rpm, load, seconds, rpm_end=None):
    out = BUILD / f"cpp_{int(rpm)}_{load:.2f}_{int(rpm_end or rpm)}.bin"
    args = [str(EXE), str(rpm), str(load), str(seconds), str(out)]
    if rpm_end is not None:
        args.append(str(rpm_end))
    r = subprocess.run(args, capture_output=True, text=True, check=True)
    data = out.read_bytes()
    return list(struct.unpack(f"<{len(data)//8}d", data)), r.stdout.strip()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--wav", action="store_true")
    ap.add_argument("--seconds", type=float, default=1.0)
    args = ap.parse_args()
    build()
    p = es.load_params()
    ok = True
    for rpm, load in ((800.0, 0.0), (2000.0, 0.5)):
        cpp, info = run_cpp(rpm, load, args.seconds)
        py, _, _, _ = es.render(p, lambda t, r=rpm: r, load, args.seconds)
        n = min(len(cpp), len(py))
        err = max(abs(a - b) for a, b in zip(cpp[:n], py[:n]))
        rms = math.sqrt(sum(x * x for x in py[:n]) / n)
        rel = err / rms
        ok &= rel < 1e-6
        print(f"{rpm:.0f} rpm load {load}: {n} samples, max |C++ - Python| = {err:.3e} Pa "
              f"({rel:.1e} of RMS {rms:.3f} Pa). C++: {info}")
    if args.wav:
        fs = int(p["output.sample_rate"])
        full = p["output.full_scale_pressure"]
        for rpm, load, secs, rpm_end, name in (
            (800.0, 0.0, 8.0, None, "cpp_hl230_0800rpm_idle.wav"),
            (2000.0, 0.5, 8.0, None, "cpp_hl230_2000rpm_load50.wav"),
            (800.0, 0.4, 12.0, 2500.0, "cpp_hl230_ramp_0800_2500rpm_load40.wav"),
        ):
            x, info = run_cpp(rpm, load, secs, rpm_end)
            peak = es.write_wav(es.OUT / name, x, fs, full)
            print(f"{name}: {es.spl(x):.1f} dB SPL, peak {peak:.2f}. {info}")
    print("MATCH" if ok else "MISMATCH")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
