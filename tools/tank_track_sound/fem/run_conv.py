"""Mesh convergence study driver (2026-12-17). Runs modal.py for each part
at several mesh-size scales in separate processes and logs time and peak
memory. Scale 1.0 is the production mesh (writes fem/out with shapes)."""
import resource, subprocess, sys, time, json
from pathlib import Path
HERE = Path(__file__).parent
PLAN = [("link", [1.4, 1.0, 0.7]), ("wheel", [1.4, 1.0, 0.7]),
        ("idler", [1.4, 1.0, 0.75]), ("sprocket", [1.4, 1.0, 0.8])]
if len(sys.argv) > 1:
    PLAN = [(p, s) for p, s in PLAN if p in sys.argv[1:]]
log = HERE / "conv" / "run_log.jsonl"
log.parent.mkdir(exist_ok=True)
for part, scales in PLAN:
    for s in scales:
        out = HERE / "out" if s == 1.0 else HERE / "conv" / f"s{s}"
        args = [sys.executable, str(HERE / "modal.py"), "--scale", str(s), "--out", str(out), part]
        if s != 1.0:
            args.insert(-1, "--no-shapes")
        t0 = time.time()
        r = subprocess.run(args, capture_output=True, text=True)
        rss = resource.getrusage(resource.RUSAGE_CHILDREN).ru_maxrss / 1e6
        rec = {"part": part, "scale": s, "rc": r.returncode, "s": round(time.time() - t0, 1),
               "max_rss_gb_so_far": round(rss, 2),
               "line": (r.stdout.strip().splitlines() or [""])[-1], "err": r.stderr[-400:] if r.returncode else ""}
        print(json.dumps(rec, ensure_ascii=False), flush=True)
        with log.open("a", encoding="utf-8") as f:
            f.write(json.dumps(rec, ensure_ascii=False) + "\n")
