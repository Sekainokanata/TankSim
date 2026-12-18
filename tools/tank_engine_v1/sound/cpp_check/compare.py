"""Build the standalone C++ renderer and compare it with the Python model.

    python sound/cpp_check/compare.py            # 800 rpm idle and 2000 rpm load 0.5, 1 s each
    python sound/cpp_check/compare.py --wav      # also write C++ WAVs, including a 800 -> 2500 rpm ramp

Windows: needs MSVC (vcvars64.bat; set VCVARS if it is not in the default place).
Linux (Duet cloud, 2026-12-17): builds with g++ (set CXX for another compiler).

The run's log is written to out/render_log_cpp.txt by this script, and the WAV
names are made from the rpm and load values, so the log and the file names
cannot disagree again (2026-12-17: render_log.txt named a load 0.6 ramp while
the file was load 0.4).
"""
from __future__ import annotations

import argparse
import math
import os
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import engine_sound as es  # noqa: E402

SRC = es.ROOT / "UE" / "TankSim" / "Source" / "TankSim" / "EngineSound"
BUILD = es.OUT / "cpp_check"
# On Linux the shared folder may not allow running programs (Duet cloud: /mnt/project-files
# is mounted without exec), so the binary goes to the temp folder; the .bin outputs stay in BUILD.
EXE = (BUILD / "hl230_check.exe") if os.name == "nt" else \
    Path(os.environ.get("HL230_BUILD", tempfile.gettempdir())) / "hl230_check"
VCVARS = os.environ.get("VCVARS", r"C:\Visual Studio Data\VC\Auxiliary\Build\vcvars64.bat")

# ramp for the listening WAV: one place, the file name and the log are made from it
RAMP = (800.0, 2500.0, 0.4, 12.0)   # rpm start, rpm end, load, seconds


def build(log=print):
    BUILD.mkdir(parents=True, exist_ok=True)
    if os.name != "nt":
        cxx = os.environ.get("CXX", "g++")
        cmd = [cxx, "-O2", "-std=c++17", "-Wall", "-Wextra", f"-I{SRC}", str(HERE / "main.cpp"),
               str(SRC / "HL230ExhaustModel.cpp"), str(SRC / "HL230SoundParams.cpp"), "-o", str(EXE)]
        r = subprocess.run(cmd, capture_output=True, text=True)
        if r.returncode != 0:
            print(r.stdout, r.stderr)
            raise SystemExit("C++ build failed")
        warn = [l for l in r.stderr.splitlines() if "warning" in l]
        log(f"built with {cxx}: {len(warn)} warnings")
        for l in warn:
            log(l)
        return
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
    for l in warn:
        log(l)


def run_cpp(rpm, load, seconds, rpm_end=None):
    out = BUILD / f"cpp_{int(rpm)}_{load:.2f}_{int(rpm_end or rpm)}.bin"
    args = [str(EXE), str(rpm), str(load), str(seconds), str(out)]
    if rpm_end is not None:
        args.append(str(rpm_end))
    r = subprocess.run(args, capture_output=True, text=True, check=True)
    data = out.read_bytes()
    return list(struct.unpack(f"<{len(data)//8}d", data)), r.stdout.strip()


def tag(load: float) -> str:
    return "idle" if load == 0.0 else f"load{round(load * 100):02d}"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--wav", action="store_true")
    ap.add_argument("--seconds", type=float, default=1.0)
    args = ap.parse_args()
    log = es.Tee(es.OUT / "render_log_cpp.txt")
    build(log)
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
        log(f"{rpm:.0f} rpm load {load}: {n} samples, max |C++ - Python| = {err:.3e} Pa "
            f"({rel:.1e} of RMS {rms:.3f} Pa). C++: {info}")
    if args.wav:
        fs = int(p["output.sample_rate"])
        full = p["output.full_scale_pressure"]
        log(f"WAV full scale: 1.0 = {full} Pa ({20 * math.log10(full / 20e-6):.1f} dB SPL), the same for every WAV")
        r0, r1, lr, sr = RAMP
        for rpm, load, secs, rpm_end in ((800.0, 0.0, 8.0, None), (2000.0, 0.5, 8.0, None), (r0, lr, sr, r1)):
            if rpm_end is None:
                name = f"cpp_hl230_{int(rpm):04d}rpm_{tag(load)}.wav"
            else:
                name = f"cpp_hl230_ramp_{int(rpm):04d}_{int(rpm_end):04d}rpm_{tag(load)}.wav"
            x, info = run_cpp(rpm, load, secs, rpm_end)
            peak = es.write_wav(es.OUT / name, x, fs, full)
            log(f"{name}: rpm {rpm:.0f}{'' if rpm_end is None else f' -> {rpm_end:.0f}'}, load {load:.2f}, "
                f"{es.spl(x):.1f} dB SPL, peak {peak:.2f} ({es.dbfs(peak):+.1f} dBFS, {peak * full:.2f} Pa)"
                f"{'  CLIPPED' if peak > 1.0 else ''}. {info}")
    log("MATCH" if ok else "MISMATCH")
    log.close()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
