"""Bake the interior transfer functions for the C++ library (tank_interior_sound INTERFACE 4.1 step 2).

    python3 tools/bake_interior.py                       all 5 crew, 3 hatch states
    python3 tools/bake_interior.py --crew driver commander
    python3 tools/bake_interior.py --states closed
    python3 tools/bake_interior.py --add                 only the points a bank made before does not have yet

Output in data/interior/:
    index.json                 representative points, which source uses which point, states, files
    ir_<crew>_<state>.f32      float32 little endian, [rep][ear L, R][65536] impulse responses

Reads (never writes) tank_interior_sound (isound): the transfer functions are exactly
isound.render._H(Interior(state), source, ear), as the Python listening renders use them
(65536-point circular impulse response, linear convolution with the signal). Only the
choice of representative points is new (INTERFACE 4.2, written here for the first time):

  int_ac, bay_ac   each distinct position (and solid case) is its own point
  force            per panel, sorted by x and split into at most 4 groups of near equal
                   size; the point is the mean position of the group
  ext_ac           exhaust L / R, intake, hull front, turret shell, the engine deck L / C / R
                   (z >= 1.5 m) and front / mid / rear x left / right at track height
                   (front x > -0.3 m, rear x < -2.6 m); the point is the mean position
  aperture         one point per opening; the hatch state sets the open area (state open:
                   the full area, else the closed leak radius from the source)

The list of sources comes from the Python scenes drive and traverse (isound.render) and the
weapon thread's interior_sources.json: about 80 s to build on 4 cores. index.json also gives,
for every source, how far the level at each ear moves when it uses its point instead of its
own position (1/3-octave bands 50 Hz - 10 kHz, max over bands, state closed and open).

Default --points own: every source its own point (104), so the C++ output is the
Python render's. --points grouped: the grouping above (64 points; index.json gives the
level change, up to 3.8 dB summed over bands for the track sources with hatches closed).

Size: about 64 points x 2 ears x 256 KiB = 29 MiB per crew per state (all: about 440 MiB).
A game needs only the crew positions it lets the player take.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

import numpy as np
from pyroot import PY_ROOT  # noqa: E402

HERE = Path(__file__).resolve().parents[1]
ISOUND = PY_ROOT / "tank_interior_sound"

STATES = {
    "closed": {},
    "commander_open": {"commander_hatch": 1.0},
    "open": {"commander_hatch": 1.0, "loader_hatch": 1.0, "driver_hatch": 1.0, "radio_hatch": 1.0},
}


def isound():
    if str(ISOUND) not in sys.path:
        sys.path.insert(0, str(ISOUND))
    sys.dont_write_bytecode = True
    from isound import paths as PA, render as R, sources as S
    from isound.params import P
    return PA, R, S, P


class Rep:
    def __init__(self, rid, kind, pos, panel=None, meta=None, members=()):
        self.id, self.kind, self.pos, self.panel = rid, kind, tuple(float(v) for v in pos), panel
        self.meta = dict(meta or {})
        self.members = list(members)

    # the source object isound.render._H expects
    def src(self, hatches):
        class _S:
            pass
        s = _S()
        s.kind, s.pos, s.panel, s.meta = self.kind, self.pos, self.panel, dict(self.meta)
        if self.kind == "aperture":
            name = s.meta["opening"]
            s.meta["radius"] = None if hatches.get(name, 0.0) > 0 else s.meta.get("radius_closed")
        return s

    def json(self):
        m = {k: (list(v) if isinstance(v, tuple) else v) for k, v in self.meta.items()}
        return {"id": self.id, "kind": self.kind, "pos_m": [round(v, 4) for v in self.pos],
                "panel": self.panel, "meta": m, "sources": self.members}


def source_list():
    """[(name, kind, pos, panel, meta)] of the Python scenes drive + traverse and the weapons."""
    PA, R, S, P = isound()
    sc = R._scripts()
    out = {}
    for name in ("drive", "traverse", "smoke_fan"):     # smoke_fan: 2026-12-18 (turret smoke extractor)
        src, _, _ = R.build_sources(name, sc[name])
        for s in src:
            out[s.name] = (s.name, s.kind, tuple(s.pos), s.panel, dict(s.meta or {}))
    for s in S.weapons(None, None, "closed"):
        out[s.name] = (s.name, s.kind, tuple(s.pos), s.panel, dict(s.meta or {}))
    for s in openings(P):                               # all but the loader's hatch, which is there already
        out.setdefault(s[0], s)
    return list(out.values())


def openings(P):
    """What the blast of the main gun comes in by with the hatches shut: (name, "aperture", pos, None, meta) each."""
    import importlib.util
    spec = importlib.util.spec_from_file_location("vframe", PY_ROOT / "tank_common" / "vframe.py")
    vf = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(vf)
    muzzle, leak = tuple(vf.load().muzzle_position(0.0, 0.0)), P("closed_leak_radius")
    return [(f"{k}_aperture", "aperture", tuple(o["pos"]), None,
             {"opening": k, "radius": float(leak[k]) if k in leak else None, "toward": muzzle}) for k, o in P("openings").items()]


def _ext_cell(name, pos):
    x, y, z = pos
    if name.startswith("exhaust_"):
        return name
    if name in ("intake", "hull_front", "turret_shell_ext"):
        return name
    side = "L" if y > 0.3 else ("R" if y < -0.3 else "C")
    if z >= 1.5:
        return "deck_" + side
    part = "front" if x > -0.3 else ("rear" if x < -2.6 else "mid")
    return f"ext_{part}_{side}"


def representatives(srcs, own=False):
    if own:                                               # every source its own point
        reps = []
        for name, kind, pos, panel, meta in srcs:
            m = {"solid": meta["solid"]} if meta.get("solid") else {}
            if kind == "aperture":
                m = {"opening": meta["opening"], "toward": tuple(meta["toward"]) if meta.get("toward") else None,
                     "radius_closed": meta.get("radius")}
            reps.append(Rep(name, kind, pos, panel=panel, meta=m, members=[name]))
        return reps
    reps, by_key = [], {}
    keep = ("solid", "opening", "toward", "radius")
    for name, kind, pos, panel, meta in srcs:
        if kind in ("int_ac", "bay_ac"):
            key = (kind, tuple(round(v, 2) for v in pos), meta.get("solid"))
            if key not in by_key:
                by_key[key] = Rep(name, kind, pos, meta={"solid": meta["solid"]} if meta.get("solid") else {})
                reps.append(by_key[key])
            by_key[key].members.append(name)
        elif kind == "aperture":
            key = ("aperture", meta["opening"])
            if key not in by_key:
                m = {"opening": meta["opening"], "toward": tuple(meta["toward"]) if meta.get("toward") else None,
                     "radius_closed": meta.get("radius")}
                by_key[key] = Rep(name, kind, pos, meta=m)
                reps.append(by_key[key])
            by_key[key].members.append(name)
    ext = {}
    for name, kind, pos, panel, meta in srcs:
        if kind == "ext_ac":
            ext.setdefault(_ext_cell(name, pos), []).append((name, pos))
    for cell, lst in ext.items():
        p = np.mean([q for _, q in lst], 0)
        reps.append(Rep(cell, "ext_ac", p, members=[n for n, _ in lst]))
    forces = {}
    for name, kind, pos, panel, meta in srcs:
        if kind == "force":
            forces.setdefault(panel, []).append((name, pos))
    for panel, lst in forces.items():
        lst.sort(key=lambda t: t[1][0])
        k = min(4, len(lst))
        for g, part in enumerate(np.array_split(np.arange(len(lst)), k)):
            names = [lst[i][0] for i in part]
            p = np.mean([lst[i][1] for i in part], 0)
            reps.append(Rep(f"force_{panel}_{g}", "force", p, panel=panel, members=names))
    return reps


def ears_of(crew):
    PA, R, S, P = isound()
    pos, _ = R._crew_positions()
    return {c: [tuple(float(v) for v in e) for e in R.ears(pos[c])] for c in crew}


def ir(I, rep, hatches, pe):
    """65536-point impulse response, as isound.render.render_positions makes it."""
    PA, R, S, P = isound()
    H = R._H(I, rep.src(hatches), pe)
    return np.fft.irfft(H, PA.NFFT)


def band_db(H, F, edges):
    p = np.abs(H) ** 2
    out = []
    for lo, hi in edges:
        m = (F >= lo) & (F < hi)
        out.append(10 * math.log10(p[m].mean() + 1e-30))
    return np.array(out)


def cluster_error(I, reps, srcs, hatches, pe):
    """max over 1/3-octave bands of |level with the point - level with its own position| (dB)."""
    PA, R, S, P = isound()
    fc = 1000 * 2 ** (np.arange(-13, 11) / 3)
    edges = [(f / 2 ** (1 / 6), f * 2 ** (1 / 6)) for f in fc]
    own = {n: (k, pos, pan, m) for n, k, pos, pan, m in srcs}
    res = {}
    for rep in reps:
        Hr = R._H(I, rep.src(hatches), pe)
        if not np.any(Hr):
            continue
        br = band_db(Hr, PA.F, edges)
        for n in rep.members:
            k, pos, pan, m = own[n]
            r2 = Rep(n, k, pos, panel=pan, meta=rep.meta if k == "aperture" else
                     ({"solid": m["solid"]} if m.get("solid") else {}))
            Hs = R._H(I, r2.src(hatches), pe)
            if not np.any(Hs):
                continue
            bs = band_db(Hs, PA.F, edges)
            ok = bs > bs.max() - 40                           # bands that carry the source
            bb = 10 * math.log10((10 ** (br / 10)).sum() / (10 ** (bs / 10)).sum())
            res[n] = [round(float(np.max(np.abs(br - bs)[ok])) if ok.any() else 0.0, 2), round(bb, 2)]
    return res


def headset_block():
    PA, R, S, P = isound()
    from scipy.signal import butter
    h = np.fft.irfft(PA.headset_filter() * np.exp(-1j * PA.W * 0.002), PA.NFFT)
    lo, hi = P("headset", "intercom_band")
    sos = butter(2, [lo, hi], "band", fs=48000, output="sos")
    return h, {"intercom_band_hz": [lo, hi], "intercom_hiss_db": P("headset", "intercom_hiss_db"),
               "hiss_sos": sos.tolist(),
               "note": "isound.render.headset: y conv h (2 ms delay) + band-passed noise scaled to hiss_db (re 20 uPa, rms)"}


def add(out):
    """Append the missing points to every file of the bank in out; the others stay as they are."""
    PA, R, S, P = isound()
    idx = json.loads((out / "index.json").read_text(encoding="utf-8"))
    if idx["points"] != "own":
        raise SystemExit("--add: only for a bank with --points own")
    have = {r["id"]: r for r in idx["reps"]}
    reps = representatives(source_list(), own=True)
    moved = [r.id for r in reps if r.id in have and r.json()["pos_m"] != have[r.id]["pos_m"]]
    if moved:
        raise SystemExit(f"--add: these points are somewhere else now, bake the whole bank: {moved}")
    new = [r for r in reps if r.id not in have]
    ears, size = ears_of(idx["crew"]), len(have) * 2 * PA.NFFT * 4
    for st, hat in idx["states"].items():
        I = PA.Interior(hat)
        for c in idx["crew"]:
            fn = idx["files"].get(f"{c}/{st}")
            if not fn:
                continue
            h = np.array([[ir(I, r, hat, pe) for pe in ears[c]] for r in new], "<f4")
            with open(out / fn, "r+b") as f:                 # what a broken run left behind the old points is overwritten
                f.seek(size)
                f.write(h.tobytes())
                f.truncate()
            print(st, c, flush=True)
    idx["reps"] += [r.json() for r in new]
    idx["source_to_rep"].update({r.id: r.id for r in new})
    (out / "index.json").write_text(json.dumps(idx, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"{len(new)} points added: {', '.join(r.id for r in new)}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--crew", nargs="*", default=None)
    ap.add_argument("--states", nargs="*", default=list(STATES))
    ap.add_argument("--out", default=str(HERE / "data" / "interior"))
    ap.add_argument("--points", choices=["grouped", "own"], default="own",
                    help="own: every source its own point (no grouping error, about 1.6x the convolutions)")
    ap.add_argument("--add", action="store_true", help="keep the bank that is there and add the points it lacks")
    a = ap.parse_args()
    PA, R, S, P = isound()
    crew = a.crew or list(R.CREW)
    out = Path(a.out)
    if a.add:
        return add(out)
    out.mkdir(parents=True, exist_ok=True)
    t0 = time.time()
    srcs = source_list()
    reps = representatives(srcs, own=a.points == "own")
    print(f"{len(srcs)} sources -> {len(reps)} points ({time.time() - t0:.0f} s)", flush=True)
    ears = ears_of(crew)
    files, silent, errs = {}, {}, {}
    for st in a.states:
        hat = STATES[st]
        I = PA.Interior(hat)
        silent[st] = []
        for c in crew:
            buf = np.zeros((len(reps), 2, PA.NFFT), np.float32)
            for i, rep in enumerate(reps):
                for e, pe in enumerate(ears[c]):
                    buf[i, e] = ir(I, rep, hat, pe)
            fn = f"ir_{c}_{st}.f32"
            buf.astype("<f4").tofile(out / fn)
            files[f"{c}/{st}"] = fn
            if c == crew[0]:
                silent[st] = [rep.id for i, rep in enumerate(reps) if not np.any(buf[i])]
            print(st, c, f"{time.time() - t0:.0f} s", flush=True)
        if st in ("closed", "open"):
            errs[st] = cluster_error(I, reps, srcs, hat, ears[crew[0]][0])
    h, hs = headset_block()
    h.astype("<f4").tofile(out / "headset.f32")
    hs["file"] = "headset.f32"
    idx = {
        "about": "tank_interior_sound transfer functions (isound.render._H), baked by tools/bake_interior.py",
        "fs": 48000, "taps": int(PA.NFFT), "layout": "[rep][ear 0 = left (+y), 1 = right][taps], float32 LE",
        "frame": "vehicle (tank_common/vehicle_frame.yaml), m, turret 0 deg",
        "crew": crew, "ears_m": {c: [[round(v, 4) for v in e] for e in ears[c]] for c in crew},
        "states": {s: STATES[s] for s in a.states},
        "state_note": "half-open hatch: mix the two states' outputs by open area (INTERFACE 4.2); switch over 0.3 s",
        "reps": [r.json() for r in reps],
        "source_to_rep": {n: r.id for r in reps for n in r.members},
        "silent": silent,
        "files": files,
        "headset": hs,
        "points": a.points,
        "cluster_error_db": {"what": "[max over 1/3-oct bands (50 Hz-10 kHz, within 40 dB of the source's top band), "
                                     "sum of those bands] of the level change from using the point instead of the "
                                     f"source's own position, at {crew[0]} left ear",
                             **errs},
    }
    (out / "index.json").write_text(json.dumps(idx, ensure_ascii=False, indent=1), encoding="utf-8")
    print("done", f"{time.time() - t0:.0f} s")


if __name__ == "__main__":
    main()
