import json, sys, numpy as np
sys.path.insert(0, "/mnt/project-files/tank_track_sound/fem")
from conv_compare import band_db, BANDS
for p in ("wheel", "link"):
    a = json.load(open(f"/tmp/fem57/modes_{p}.json", encoding="utf-8")); b = json.load(open(f"/tmp/fem57_s08/modes_{p}.json", encoding="utf-8"))
    fa, fb = np.array(a["f_hz"]), np.array(b["f_hz"])
    n = min(len(fa), len(fb))
    rel = np.abs(fa[:n] / fb[:n] - 1)
    print(p, "modes 1.0/0.8:", len(fa), len(fb))
    for lo, hi in ((0, 1000), (1000, 2000), (2000, 4000), (4000, 5700)):
        m = (fb[:n] >= lo) & (fb[:n] < hi)
        if m.any(): print(f"  {lo}-{hi} Hz: n={m.sum()} mean {rel[m].mean()*100:.2f}% max {rel[m].max()*100:.2f}%")
    da, db = band_db(a), band_db(b)
    print("  band dB (1.0 minus 0.8):", {fc: round(float(x - y), 2) for fc, x, y in zip(BANDS, da, db) if np.isfinite(x) and np.isfinite(y)})
    for fc in (2000, 4000):
        sa = ((fa >= fc/2**.5) & (fa < fc*2**.5)).sum(); sb = ((fb >= fc/2**.5) & (fb < fc*2**.5)).sum()
        print(f"  modes in {fc} band: {sa} / {sb}")
for p in ("link","wheel","idler","sprocket"):
    a=json.load(open(f"/tmp/fem57/modes_{p}.json", encoding="utf-8")); o=json.load(open(f"/tmp/fem_old/modes_{p}.json", encoding="utf-8"))
    print(p, len(o["f_hz"]), "->", len(a["f_hz"]), "modes, top", o["f_hz"][-1], "->", a["f_hz"][-1], "s", a["seconds"],
      "bands old", np.round(band_db(o),1).tolist(), "new", np.round(band_db(a),1).tolist())
