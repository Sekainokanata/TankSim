"""Engine sound v1 (HL 230 exhaust model) as a function, for the other sound folders.

Replaces the stand-in engine (tank_track_sound/engine_start/estart) where a folder
needs the exhaust: give the engine speed and load per sample, get the sound
pressure 1 m from each muffler outlet and the firing times.

    import sys; sys.path.insert(0, "/mnt/project-files/tank_engine_v1")   # PC: D:\\TankSim\\tools\\tank_engine_v1
    from v1entry import engine as V1
    res = V1.render(rpm, load)              # numpy arrays, 48 kHz, same length
    res.exhaust_L, res.exhaust_R            # Pa at 1 m from each outlet (= Pa*m), mono
    res.fire_time, res.fire_cyl             # firing notifications (s from the first sample, cylinder 1..12)
    res.positions["exhaust_L"]              # outlet position in the common vehicle frame (m)
    load = V1.load_from_torque(rpm, T_eng)  # brake torque (N*m) -> load 0..1 of the v1 model

The model itself is ../sound/engine_sound.py (Python, the reference) and
../UE/TankSim/Source/TankSim/EngineSound/HL230ExhaustModel.* (C++, what UE runs).
backend="cpp" (default when a C++ compiler is found) builds the C++ model into a
shared library in the temp folder and is about 50 times faster than "python";
both give the same samples (checked by v1entry/check.py). The C++ parameters are
generated from the current yaml at build time, so the two cannot drift apart.

Written 2026-12-17 in the Duet cloud (本拠の修正依頼 §2). See ../INTERFACE.md.
"""
from __future__ import annotations

import ctypes
import hashlib
import math
import os
import shutil
import subprocess
import sys
import tempfile
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent                                   # tank_engine_v1 (same layout as D:\TankSim)
SOUND = ROOT / "sound"
SRC = ROOT / "UE" / "TankSim" / "Source" / "TankSim" / "EngineSound"
if str(SOUND) not in sys.path:
    sys.path.insert(0, str(SOUND))
import engine_sound as ES  # noqa: E402

FS = 48000
PREROLL = 0.6      # s, the same as engine_sound.render(): fills the pipes before the first output sample

# Bank 0 = cylinders 1-6 feeds the vehicle's RIGHT muffler (本拠's decision 4-2, 2026-12-17):
# D 655/31c p.62 (PDF p.33) "seen from the flywheel, the master rods are right (cylinders 7-12)
# and the link rods left (1-6)"; the Tiger's flywheel is at the front (D 656/21 p.13), so facing
# rearward from it, the left hand is the vehicle's right. Until 2026-12-17 this was "L" (a guess).
BANK0_SIDE = "R"


# ------------------------------------------------------------------ positions
def _frame():
    for p in (Path(os.environ.get("TANK_COMMON", "")), ROOT.parent / "tank_common"):
        if p and (p / "vframe.py").exists():
            if str(p) not in sys.path:
                sys.path.insert(0, str(p))
            import vframe
            return vframe.load()
    return None


def outlet_positions() -> dict:
    """Muffler outlets in the common vehicle frame (X forward from the first road-wheel
    axle, Y left from the hull centreline, Z up from the ground; m), from
    tank_common/vehicle_frame.yaml engine_deck.exhaust_outlets. Falls back to the
    values copied on 2026-12-17 if tank_common is not next to this folder."""
    F = _frame()
    if F is not None:
        L, R = F.value("engine_deck", "exhaust_outlets")
        G = F.value("engine_deck", "intake_grille")
    else:
        L, R = [-4.8427, 0.861, 1.880], [-4.8427, -0.861, 1.880]
        G = [-3.500, 0.0, 1.850]
    return {"exhaust_L": np.array(L, float), "exhaust_R": np.array(R, float), "intake": np.array(G, float)}


# ------------------------------------------------------------------ result
@dataclass
class V1Result:
    fs: int
    exhaust_L: np.ndarray          # Pa at 1 m from the left outlet (Pa*m)
    exhaust_R: np.ndarray          # Pa at 1 m from the right outlet
    rpm: np.ndarray
    load: np.ndarray
    fire_sample: np.ndarray        # int64, sample index from the first output sample (preroll excluded)
    fire_cyl: np.ndarray           # int32, 1..12
    backend: str
    positions: dict = field(default_factory=outlet_positions)
    bank0_side: str = BANK0_SIDE
    intake: np.ndarray | None = None   # Pa at 1 m from the intake grille (Pa*m), 4 carburettors summed
                                       # (render(..., intake=True); positions["intake"])

    @property
    def fire_time(self) -> np.ndarray:
        return self.fire_sample / float(self.fs)

    @property
    def p1m(self) -> np.ndarray:
        """Both outlets summed, as one point 1 m away (what engine_sound.render's p1m and UE use)."""
        return self.exhaust_L + self.exhaust_R

    def spl_db(self, x=None) -> float:
        x = self.p1m if x is None else x
        return 10 * math.log10(max(float(np.mean(np.square(x))), 1e-30) / 4e-10)


# ------------------------------------------------------------------ load <-> torque
_TQ = None


def _torque_table():
    """Brake torque of the v1 cycle model on a grid of rpm x load (N*m): the same cycle,
    friction and no-load intake pressure that the sound model uses."""
    global _TQ
    if _TQ is None:
        cyc = ES.Cycle(ES.load_params())
        rpms = ES.NOLOAD_RPM0 + ES.NOLOAD_STEP * np.arange(ES.NOLOAD_N)
        loads = np.linspace(0.0, 1.0, 41)
        tq = np.zeros((len(rpms), len(loads)))
        for i, r in enumerate(rpms):
            p0 = cyc.noload_intake(r)
            for j, l in enumerate(loads):
                tq[i, j] = cyc.bmep(r, p0 + l * (cyc.p_full - p0)) * cyc.vd * cyc.n_cyl / (4 * math.pi)
        _TQ = (rpms, loads, tq)
    return _TQ


def _curves(rpm):
    """Torque-vs-load curve at each rpm (blend of the two neighbouring grid rows)."""
    rpms, loads, tq = _torque_table()
    rpm = np.clip(rpm, rpms[0], rpms[-1])
    fi = (rpm - rpms[0]) / (rpms[1] - rpms[0])
    i = np.minimum(fi.astype(int), len(rpms) - 2)
    a = (fi - i)[:, None]
    return (1 - a) * tq[i] + a * tq[i + 1], loads


def torque_at(rpm, load) -> np.ndarray:
    """Brake torque (N*m) of the v1 model at rpm and load 0..1 (load 0 = 0 N*m by definition)."""
    rpm, load = np.broadcast_arrays(np.atleast_1d(np.asarray(rpm, float)), np.atleast_1d(np.asarray(load, float)))
    out = np.empty(rpm.shape)
    for s in range(0, len(rpm), 50000):
        c, loads = _curves(rpm[s:s + 50000])
        x = np.clip(load[s:s + 50000], 0, 1) * (len(loads) - 1)
        j = np.minimum(x.astype(int), len(loads) - 2)
        f = x - j
        r = np.arange(len(j))
        out[s:s + 50000] = (1 - f) * c[r, j] + f * c[r, j + 1]
    return out


SMOOTH_HZ = 10.0   # load_from_torque: low-pass of the torque before it becomes a load (see there)


def _smooth(x, hz, fs=FS):
    """Zero-phase low-pass (one-pole forward and backward, twice: 4 poles at `hz`)."""
    a = math.exp(-2.0 * math.pi * hz / fs)
    try:
        from scipy.signal import lfilter
        f = lambda v: lfilter([1.0 - a], [1.0, -a], v, zi=[a * v[0]])[0]
    except ImportError:            # same filter without scipy (slower)
        def f(v):
            out = np.empty_like(v)
            y = v[0]
            for i, xv in enumerate(v):
                y = (1.0 - a) * xv + a * y
                out[i] = y
            return out
    y = np.asarray(x, float)
    for _ in range(2):
        y = f(y)[::-1]
        y = f(y)[::-1]
    return y


def load_from_torque(rpm, torque, report: bool = False, smooth_hz: float | None = SMOOTH_HZ):
    """Load 0..1 that gives the brake torque `torque` (N*m) at `rpm`, per sample (the torque
    rises monotonically with load at a fixed rpm, so this inverts torque_at). Negative
    torque (engine braking, clutch out) gives 0; more than full load gives 1.
    With report=True also returns the fraction of samples clipped at 0 and at 1.

    smooth_hz (default 10 Hz, 2026-12-18): the torque is low-passed first (zero phase, 4 poles),
    so a drivetrain torque that still carries the gas-torque pulsation of its own engine
    model (6th and 12th order, +-430..630 N*m in 4th and 7th gear) becomes the cycle-mean
    load v1 needs. Unsmoothed, the load swung 0..1 inside every cycle; v1 then fired each
    cylinder at whatever load the other model's pulsation had at that instant, so the
    exhaust level depended on the phase between the two engine models (up to 5 dB in 7th
    gear, and it changed whenever the drivetrain trace changed slightly), and the clipping
    at 0 lifted the mean load (4th gear 0.223 instead of 0.196). None = no smoothing."""
    rpm, torque = np.broadcast_arrays(np.atleast_1d(np.asarray(rpm, float)), np.atleast_1d(np.asarray(torque, float)))
    if smooth_hz and len(torque) > 1:
        torque = _smooth(torque, smooth_hz)
        rpm = np.asarray(rpm, float)
    out = np.empty(rpm.shape)
    over = 0
    for s in range(0, len(rpm), 50000):
        c, loads = _curves(rpm[s:s + 50000])
        t = torque[s:s + 50000]
        k = np.sum(c < t[:, None], axis=1)                    # first grid load with torque >= t
        k = np.clip(k, 1, len(loads) - 1)
        r = np.arange(len(t))
        t0, t1 = c[r, k - 1], c[r, k]
        f = np.clip((t - t0) / np.maximum(t1 - t0, 1e-9), 0, 1)
        out[s:s + 50000] = loads[k - 1] + f * (loads[k] - loads[k - 1])
        over += int(np.sum(t > c[:, -1]))
    out = np.clip(out, 0.0, 1.0)
    if report:
        return out, {"below_zero": float(np.mean(torque < 0)), "above_full": over / max(len(rpm), 1)}
    return out


# ------------------------------------------------------------------ C++ backend
_LIBS = {}          # overrides key -> loaded C++ library
_ES_LOAD = ES.load_params


def _params_with(overrides):
    """engine_sound.load_params() with some values replaced (e.g. {"gas.wall_loss_scale": 4.0})."""
    p = _ES_LOAD()
    for k, v in (overrides or {}).items():
        if k not in p:
            raise KeyError(f"unknown parameter {k!r} (names are 'section.name' of engine_sound.yaml / engine.yaml)")
        p[k] = v
    return p


def _okey(overrides):
    return tuple(sorted((overrides or {}).items()))


def _cxx():
    return os.environ.get("CXX") or shutil.which("g++") or shutil.which("clang++")


def _build_lib(overrides=None):
    """Compile HL230ExhaustModel.cpp + parameters generated from the current yaml + the C
    entry into a shared library in the temp folder (the shared project folder may not
    allow loading programs). Rebuilt when any source or the yaml changes."""
    import gen_ue_params as GEN
    cxx = _cxx()
    if not cxx:
        raise RuntimeError("no C++ compiler (set CXX, or use backend='python')")
    build = Path(os.environ.get("HL230_BUILD", tempfile.gettempdir())) / "hl230_v1entry"
    build.mkdir(parents=True, exist_ok=True)
    # Generate the parameters into a private temp file, then name everything by the content
    # hash and move files into place atomically, so that several processes (with different
    # yaml files) can share one build folder (2026-12-17: a shared fixed file name let one
    # process compile another's parameters).
    fd, tmp_params = tempfile.mkstemp(suffix=".cpp", dir=build)
    os.close(fd)
    old_target = GEN.TARGET
    try:
        GEN.TARGET = Path(tmp_params)
        import contextlib, io
        old_lp = GEN.es.load_params
        GEN.es.load_params = lambda: _params_with(overrides)
        try:
            with contextlib.redirect_stdout(io.StringIO()):
                GEN.main()
        finally:
            GEN.es.load_params = old_lp
        params_src = Path(tmp_params).read_bytes()
    finally:
        GEN.TARGET = old_target
        os.unlink(tmp_params)
    others = [SRC / "HL230ExhaustModel.cpp", HERE / "hl230_capi.cpp", SRC / "HL230ExhaustModel.h",
              SRC / "HL230IntakeModel.cpp", SRC / "HL230IntakeModel.h"]
    h = hashlib.sha1(params_src)
    for s_ in others:
        h.update(Path(s_).read_bytes())
    key = h.hexdigest()[:12]
    params_cpp = build / f"HL230SoundParams_{key}.cpp"
    so = build / f"libhl230_v1_{key}{'.dll' if os.name == 'nt' else '.so'}"
    if not so.exists():
        fd, tmp = tempfile.mkstemp(suffix=".cpp", dir=build)
        with os.fdopen(fd, "wb") as f:
            f.write(params_src)
        os.replace(tmp, params_cpp)
        fd, tmp_so = tempfile.mkstemp(suffix=so.suffix, dir=build)
        os.close(fd)
        srcs = [SRC / "HL230ExhaustModel.cpp", SRC / "HL230IntakeModel.cpp", params_cpp, HERE / "hl230_capi.cpp"]
        cmd = [cxx, "-O2", "-std=c++17", "-shared", "-fPIC", f"-I{SRC}", *map(str, srcs), "-o", tmp_so]
        r = subprocess.run(cmd, capture_output=True, text=True)
        if r.returncode != 0:
            os.unlink(tmp_so)
            raise RuntimeError("C++ build failed:\n" + r.stderr)
        os.replace(tmp_so, so)
    lib = ctypes.CDLL(str(so))
    D, I64, U32, I32 = ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_int64), ctypes.c_uint32, ctypes.POINTER(ctypes.c_int32)
    lib.hl230_render.restype = ctypes.c_int64
    lib.hl230_render.argtypes = [D, D, ctypes.c_int64, U32, ctypes.c_int, D, D, I64, I32, ctypes.c_int64]
    lib.hl230_sample_rate.restype = ctypes.c_double
    lib.hl230_intake_render.restype = None
    lib.hl230_intake_render.argtypes = [D, D, ctypes.c_int64, U32, ctypes.c_int, D, D, D]
    return lib


def _render_cpp(rpm, load, seed, overrides=None):
    k = _okey(overrides)
    if k not in _LIBS:
        _LIBS[k] = _build_lib(overrides)
    _LIB = _LIBS[k]
    n = len(rpm)
    rpm = np.ascontiguousarray(rpm, float)
    load = np.ascontiguousarray(load, float)
    b0, b1 = np.zeros(n), np.zeros(n)
    cap = int(np.sum(rpm) / 60.0 / FS * 6 + 64)          # 6 firings per revolution
    fs_, fc = np.zeros(cap, np.int64), np.zeros(cap, np.int32)
    P = lambda a, t: a.ctypes.data_as(ctypes.POINTER(t))
    nf = _LIB.hl230_render(P(rpm, ctypes.c_double), P(load, ctypes.c_double), n,
                           ctypes.c_uint32(0 if seed is None else int(seed) & 0xFFFFFFFF), int(seed is not None),
                           P(b0, ctypes.c_double), P(b1, ctypes.c_double),
                           P(fs_, ctypes.c_int64), P(fc, ctypes.c_int32), cap)
    if nf > cap:
        raise RuntimeError("firing log overflow")
    return b0, b1, fs_[:nf], fc[:nf]


def _render_python(rpm, load, seed, overrides=None):
    p = _params_with(overrides)
    if seed is not None:
        p["variation.seed"] = int(seed)
    m = ES.ExhaustModel(p)
    k = m.rho0 / (4.0 * math.pi)
    n = len(rpm)
    b0, b1 = np.zeros(n), np.zeros(n)
    for i in range(n):
        m.rpm = float(rpm[i])
        m.load = float(load[i])
        _, dudt = m.process(i)
        b0[i] = k * dudt[0]
        b1[i] = k * dudt[1]
    f = np.array(m.fired, np.int64).reshape(-1, 2)
    return b0, b1, f[:, 0], f[:, 1].astype(np.int32)


# ------------------------------------------------------------------ main entry
def render(rpm, load=0.0, fs: int = FS, preroll: float = PREROLL, backend: str = "auto",
           seed: int | None = None, bank0_side: str = BANK0_SIDE, overrides: dict | None = None,
           intake: bool = True) -> V1Result:
    """Run engine v1 on a speed / load time series.

    rpm   : engine speed per sample (rpm), array, or a scalar with `n` from load
    load  : 0 (no load: idle / free running / clutch out) .. 1 (full load), array or scalar.
            From a torque: load_from_torque(rpm, T).
    fs    : must be 48000 (the model's sample rate, engine_sound.yaml output.sample_rate)
    preroll: seconds run at rpm[0], load[0] before the first output sample (pipes fill up)
    backend: "cpp", "python" or "auto" (cpp if a compiler is found)
    seed  : random seed of the cycle-to-cycle variation (None = engine_sound.yaml variation.seed)
    bank0_side: muffler fed by cylinders 1-6, "R" (default, D 655/31c p.62, decided 2026-12-17) or "L"
    overrides: replace yaml values for this call only, e.g. {"gas.wall_loss_scale": 4.0}
            (to compare settings; the value in use is the one in engine_sound.yaml)
    intake: also run the intake model (sound/intake_sound.py, C++ HL230IntakeModel; 2026-12-18)
            into res.intake (Pa*m at 1 m from engine_deck.intake_grille). Its random numbers
            are its own (intake.seed), so the exhaust samples are the same with or without it.

    rpm below 300 is held at the bottom of the model's tables (the model has no
    starting or stalling); rpm 0 stops the crank (no firings, the pipes ring down)."""
    if int(fs) != FS:
        raise ValueError(f"engine v1 runs at {FS} Hz (got {fs}); resample the result instead")
    rpm, load = np.broadcast_arrays(np.atleast_1d(np.asarray(rpm, float)), np.atleast_1d(np.asarray(load, float)))
    rpm = np.maximum(rpm, 0.0)
    load = np.clip(load, 0.0, 1.0)
    npre = int(preroll * FS)
    rr = np.concatenate([np.full(npre, rpm[0]), rpm])
    ll = np.concatenate([np.full(npre, load[0]), load])
    if backend == "auto":
        backend = "cpp" if _cxx() else "python"
    b0, b1, fsamp, fcyl = (_render_cpp if backend == "cpp" else _render_python)(rr, ll, seed, overrides)
    keep = fsamp >= npre
    L, R = (b0[npre:], b1[npre:]) if bank0_side == "L" else (b1[npre:], b0[npre:])
    it = None
    if intake:
        it = (_intake_cpp if backend == "cpp" else _intake_python)(rr, ll, None, overrides)[0][npre:]
    return V1Result(FS, L, R, rpm.copy(), load.copy(), fsamp[keep] - npre, fcyl[keep], backend,
                    bank0_side=bank0_side, intake=it)


def _intake_target(rpm, load):
    """The v1 intake-valve-closing pressure (Pa) the intake model holds in its manifolds."""
    cyc = ES.Cycle(ES.load_params())
    p0 = cyc.noload_intake(float(rpm))
    return p0 + float(load) * (cyc.p_full - p0)


def render_intake(rpm, load=0.0, preroll: float = PREROLL, backend: str = "auto", seed: int | None = None,
                  overrides: dict | None = None, probe: bool = False):
    """The intake model alone: pressure 1 m from the intake grille (Pa*m) per output sample.
    probe=True also returns the throttle area (m2) and the manifold pressure of carburettor 0 (Pa)."""
    rpm, load = np.broadcast_arrays(np.atleast_1d(np.asarray(rpm, float)), np.atleast_1d(np.asarray(load, float)))
    rpm = np.maximum(rpm, 0.0)
    load = np.clip(load, 0.0, 1.0)
    npre = int(preroll * FS)
    rr = np.concatenate([np.full(npre, rpm[0]), rpm])
    ll = np.concatenate([np.full(npre, load[0]), load])
    if backend == "auto":
        backend = "cpp" if _cxx() else "python"
    y, at, pm = (_intake_cpp if backend == "cpp" else _intake_python)(rr, ll, seed, overrides)
    return (y[npre:], at[npre:], pm[npre:]) if probe else y[npre:]


def _intake_cpp(rpm, load, seed, overrides=None):
    k = _okey(overrides)
    if k not in _LIBS:
        _LIBS[k] = _build_lib(overrides)
    lib = _LIBS[k]
    n = len(rpm)
    rpm = np.ascontiguousarray(rpm, float)
    load = np.ascontiguousarray(load, float)
    y, at, pm = np.zeros(n), np.zeros(n), np.zeros(n)
    Pd = lambda a: a.ctypes.data_as(ctypes.POINTER(ctypes.c_double))
    lib.hl230_intake_render(Pd(rpm), Pd(load), n, ctypes.c_uint32(0 if seed is None else int(seed) & 0xFFFFFFFF),
                            int(seed is not None), Pd(y), Pd(at), Pd(pm))
    return y, at, pm


def _intake_python(rpm, load, seed, overrides=None):
    import intake_sound as IS
    p = _params_with(overrides)
    if seed is not None:
        p["intake.seed"] = int(seed)
    m = IS.IntakeModel(p)
    n = len(rpm)
    y, at, pm = np.zeros(n), np.zeros(n), np.zeros(n)
    for i in range(n):
        m.rpm = float(rpm[i])
        m.load = float(load[i])
        y[i], _ = m.process()
        at[i] = m.a_throttle
        pm[i] = m.manifold_pressure(0)
    return y, at, pm


def to_propagation_npz(res: V1Result, path, intake=None, valvetrain=None):
    """Write the file tank_propagation_sound/scripts/make_wavs.py --engine-npz reads
    (keys of its INTERFACE.md 6章): exhaust_L, exhaust_R (Pa*m), intake (Pa*m), rpm, fs,
    and fire_time / fire_cyl for reference. intake: given here, else v1's own (res.intake,
    since 2026-12-18, intake_is_v1 True), else zeros."""
    n = len(res.exhaust_L)
    is_v1 = intake is None and res.intake is not None
    if intake is not None:
        it = np.asarray(intake, float)[:n]
    elif res.intake is not None:
        it = np.asarray(res.intake, float)[:n]
    else:
        it = np.zeros(n)
    d = dict(exhaust_L=res.exhaust_L, exhaust_R=res.exhaust_R, intake=it, rpm=res.rpm, fs=np.int64(res.fs),
             fire_time=res.fire_time, fire_cyl=res.fire_cyl, intake_is_v1=np.bool_(is_v1),
             intake_pos=res.positions["intake"])
    if valvetrain is not None:
        d["valvetrain"] = np.asarray(valvetrain, float)[:n]
    np.savez(path, **d)
    return path


def main(argv=None):
    """python3 v1entry/engine.py --rpm 2000 --load 0 --seconds 33 --npz v1_outlets.npz
    (constant rpm / load; --rpm-end for a linear ramp). Prints the levels."""
    import argparse
    ap = argparse.ArgumentParser(description=main.__doc__)
    ap.add_argument("--rpm", type=float, default=2000.0)
    ap.add_argument("--rpm-end", type=float)
    ap.add_argument("--load", type=float, default=0.0)
    ap.add_argument("--seconds", type=float, default=33.0)
    ap.add_argument("--backend", default="auto")
    ap.add_argument("--npz", type=Path, required=True)
    ap.add_argument("--wall-loss", type=float, help="gas.wall_loss_scale for this run (default: the yaml value)")
    a = ap.parse_args(argv)
    ov = None if a.wall_loss is None else {"gas.wall_loss_scale": a.wall_loss}
    n = int(a.seconds * FS)
    rpm = np.full(n, a.rpm) if a.rpm_end is None else np.linspace(a.rpm, a.rpm_end, n)
    res = render(rpm, a.load, backend=a.backend, overrides=ov)
    to_propagation_npz(res, a.npz)
    print(f"{a.npz}: {a.seconds} s, {res.backend}; at 1 m L {res.spl_db(res.exhaust_L):.1f} dB, "
          f"R {res.spl_db(res.exhaust_R):.1f} dB, both at one point {res.spl_db():.1f} dB; "
          f"{len(res.fire_sample)} firings; intake (v1 intake model, grille) {res.spl_db(res.intake):.1f} dB")
    return 0


if __name__ == "__main__":
    sys.exit(main())
