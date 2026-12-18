"""Join samples.npz parts of a restarted run (drop repeated times). Usage: merge_samples.py OUT part1 part2 ..."""
import sys
import numpy as np
parts = [np.load(p, allow_pickle=True) for p in sys.argv[2:]]
keys = ("t", "p", "T", "U", "F_brake", "F_walls")
cat = {k: np.concatenate([q[k] for q in parts]) for k in keys}
_, idx = np.unique(cat["t"], return_index=True)
out = {k: v[idx] for k, v in cat.items()}
for k in ("probe_cell", "probe_dist", "points", "meta"):
    out[k] = parts[-1][k]
np.savez(sys.argv[1], **out); print(len(idx), out["t"][0], out["t"][-1])
