"""Parallel version of sample.py (decomposed case, processor*/ time dirs).
Each probe is taken from the processor whose cell centre is nearest; brake/wall
forces are summed over processors. Each time is read once every processor has it,
then deleted on all processors. Usage: python sample_par.py CASE [--watch]"""
import json, shutil, sys, time
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
sys.path.insert(0, str(Path(__file__).resolve().parent))
import foamio  # noqa

P_ATM = 1e5

def tdirs(d):
    return {p.name: p for p in d.iterdir()
            if p.is_dir() and p.name.replace(".", "").replace("e-", "").isdigit() and p.name != "0"}

def main():
    case = Path(sys.argv[1]); watch = "--watch" in sys.argv
    procs = sorted(case.glob("processor*"), key=lambda p: int(p.name[9:]))
    meta = json.load(open(case / "probes_meta.json", encoding="utf-8")); pts = np.array(meta["points"])
    G = [foamio.geometry(p) for p in procs]
    best = np.full(len(pts), np.inf); owner = np.zeros(len(pts), int); cell = np.zeros(len(pts), int)
    for k, g in enumerate(G):
        d, c = cKDTree(g["cc"]).query(pts)
        m = d < best; best[m] = d[m]; owner[m] = k; cell[m] = c[m]
    faces = []
    for g in G:
        fb = {}
        for name in ("brake", "walls"):
            s, n = g["boundary"].get(name, (0, 0)); fb[name] = np.arange(s, s + n)
        faces.append(fb)
    out = case / "samples.npz"
    rec = dict(t=[], p=[], T=[], U=[], F_brake=[], F_walls=[])
    while True:
        names = [set(tdirs(p)) for p in procs]
        common = sorted(set.intersection(*names), key=float)
        done = (case / "done").exists()
        todo = common[:-1]                      # newest kept (still writing, or the restart point)
        for nm in todo:
            t = float(nm); pp = np.zeros(len(pts)); TT = np.zeros(len(pts)); UU = np.zeros((len(pts), 3))
            Fb = np.zeros(3); Fw = np.zeros(3); ok = True
            for k, (p, g) in enumerate(zip(procs, G)):
                try:
                    pf = foamio.read_field(p / nm / "p"); Tf = foamio.read_field(p / nm / "T"); Uf = foamio.read_field(p / nm / "U")
                except (FileNotFoundError, ValueError):
                    ok = False; break
                nc = len(g["cc"])
                if pf.shape[0] == 1: pf = np.full(nc, pf[0])
                if Tf.shape[0] == 1: Tf = np.full(nc, Tf[0])
                if Uf.ndim == 1: Uf = np.tile(Uf, (nc, 1))
                m = owner == k
                pp[m] = pf[cell[m]]; TT[m] = Tf[cell[m]]; UU[m] = Uf[cell[m]]
                bf, wf = faces[k]["brake"], faces[k]["walls"]
                Fb += ((pf[g["own"][bf]] - P_ATM)[:, None] * g["fa"][bf]).sum(axis=0)
                Fw += ((pf[g["own"][wf]] - P_ATM)[:, None] * g["fa"][wf]).sum(axis=0)
            if not ok:
                continue
            if ok:
                rec["t"].append(t); rec["p"].append(pp); rec["T"].append(TT); rec["U"].append(UU)
                rec["F_brake"].append(Fb); rec["F_walls"].append(Fw)
            for p in procs:
                shutil.rmtree(p / nm, ignore_errors=True)
        if todo and rec["t"]:
            np.savez(out, **{k: np.array(v) for k, v in rec.items()}, probe_cell=cell, probe_dist=best,
                     points=pts, meta=json.dumps(meta["meta"]))
        if not watch or done:
            break
        time.sleep(5)
    print(f"{len(rec['t'])} samples, last t = {rec['t'][-1] if rec['t'] else None}")

if __name__ == "__main__":
    main()
