"""Sample the written fields of the muzzle-brake case at the probe points and
integrate the pressure force on the brake; delete each time directory after
it is read (the run writes every 5 µs). Keeps p at a few snapshot times.
Usage: python sample.py CASE [--watch]   (--watch: keep polling until 'done' appears)"""
import json, shutil, sys, time
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
sys.path.insert(0, str(Path(__file__).resolve().parent))
import foamio  # noqa

KEEP = (2.5e-4, 5e-4, 1e-3, 2e-3, 3e-3)
P_ATM = 1e5

def main():
    case = Path(sys.argv[1]); watch = "--watch" in sys.argv
    g = foamio.geometry(case)
    meta = json.load(open(case / "probes_meta.json", encoding="utf-8"))
    pts = np.array(meta["points"])
    d, cell = cKDTree(g["cc"]).query(pts)
    s, n = g["boundary"]["brake"]; bf = np.arange(s, s + n)
    s2, n2 = g["boundary"]["walls"]; wf = np.arange(s2, s2 + n2)
    out = case / "samples.npz"
    rec = dict(t=[], p=[], T=[], U=[], F_brake=[], F_walls=[])
    if out.exists():
        old = np.load(out)
        for k in rec: rec[k] = list(old[k])
    keepdir = case / "snapshots"; keepdir.mkdir(exist_ok=True)
    kept = {float(p.name) for p in keepdir.iterdir()} if keepdir.exists() else set()
    while True:
        times = sorted((float(p.name), p) for p in case.iterdir()
                       if p.is_dir() and p.name.replace(".", "").replace("e-", "").isdigit() and p.name != "0")
        done = (case / "done").exists()
        todo = times if done else times[:-1]       # newest may still be being written
        for t, p in todo:
            try:
                pf = foamio.read_field(p / "p"); Tf = foamio.read_field(p / "T"); Uf = foamio.read_field(p / "U")
            except (FileNotFoundError, ValueError):
                if done: shutil.rmtree(p)
                continue
            rec["t"].append(t); rec["p"].append(pf[cell]); rec["T"].append(Tf[cell]); rec["U"].append(Uf[cell])
            rec["F_brake"].append((((pf[g["own"][bf]] - P_ATM))[:, None] * g["fa"][bf]).sum(axis=0))
            rec["F_walls"].append((((pf[g["own"][wf]] - P_ATM))[:, None] * g["fa"][wf]).sum(axis=0))
            for tk in KEEP:
                if tk not in kept and abs(t - tk) < 2.6e-6:
                    (keepdir / f"{tk:g}").mkdir(exist_ok=True); shutil.copy(p / "p", keepdir / f"{tk:g}" / "p")
                    shutil.copy(p / "T", keepdir / f"{tk:g}" / "T"); kept.add(tk)
            shutil.rmtree(p)
        if todo:
            np.savez(out, **{k: np.array(v) for k, v in rec.items()}, probe_cell=cell, probe_dist=d,
                     points=pts, meta=json.dumps(meta["meta"]))
        if not watch or done:
            break
        time.sleep(5)
    print(f"{len(rec['t'])} samples, last t = {rec['t'][-1] if rec['t'] else None}")

if __name__ == "__main__":
    main()
