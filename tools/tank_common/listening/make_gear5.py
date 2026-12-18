"""T5 listening helper: a 5th-gear steady run of the drivetrain, so the md can compare
the gearbox in 5th (95.5 dB at 1 m) with 8th (106.5 dB). The drivetrain folder has no
5th-gear WAV; this renders one with that folder's own code (read only, nothing written
there) and that folder's common gains, so it compares with its 08/09 WAVs.

    cd /mnt/project-files/tank_drivetrain_sound && python3 /mnt/project-files/tank_common/listening/make_gear5.py
Out: tank_common/listening/extra/10_5th_cruise_{exterior,interior}.wav (+ gear5_report.json)
"""
import json, sys
from pathlib import Path
import numpy as np
from scipy.io import wavfile

DT = Path("/mnt/project-files/tank_drivetrain_sound")
sys.path.insert(0, str(DT))
from dtsound import scenarios as DS, render as RD          # noqa: E402
from dtsound.params import FS                              # noqa: E402

OUT = Path(__file__).resolve().parent / "extra"
OUT.mkdir(exist_ok=True)
gains = json.loads((DT / "out/render_report.json").read_text(encoding="utf-8"))
sc = DS._cruise(5, 30.0, 10.0, "5 速で全開の走行(試聴の比較用、tank_common/listening/make_gear5.py)")
pre, note = sc.pop("pre"), sc.pop("note")
tr, ev = DS.simulate(DS.shifted(pre, **sc))
tr, ev = DS.cut(tr, ev, pre - DS.LEAD)
p, stems = RD.sources(tr, ev)
k = int(DS.LEAD * FS)
p = {s: x[k:] for s, x in p.items()}
trc = {s: x[k:] for s, x in tr.items()}
rep = {"note": note, "gain_source": "tank_drivetrain_sound/out/render_report.json", "files": {},
       "per_second": [{"t": t, "engine_rpm": round(float(trc["w0"][t * FS] * 30 / np.pi)),
                       "speed_kmh": round(float(trc["vx"][t * FS] * 3.6), 2), "gear": int(trc["gear"][t * FS])}
                      for t in range(int(len(trc["w0"]) / FS))]}
for where in ("exterior", "interior"):
    x = RD.mix(p, where)
    g = 10 ** (gains[f"gain_dbfs_per_pa_{where}"] / 20)
    peak = float(np.abs(x).max()) * g
    name = f"10_5th_cruise_{where}"
    wavfile.write(OUT / f"{name}.wav", FS, (np.clip(x * g, -1, 1) * 32767).astype(np.int16))
    rep["files"][name] = {"peak_pa": round(float(np.abs(x).max()), 4), "peak_dbfs": round(20 * np.log10(peak), 2),
                          "clipped": peak > 1.0, "gain_dbfs_per_pa": gains[f"gain_dbfs_per_pa_{where}"],
                          "leq_db_spl": round(float(10 * np.log10((x ** 2).mean() / 4e-10)), 1)}
(OUT / "gear5_report.json").write_text(json.dumps(rep, indent=1, ensure_ascii=False), encoding="utf-8")
print(json.dumps(rep["files"], indent=1), rep["per_second"][::3])
