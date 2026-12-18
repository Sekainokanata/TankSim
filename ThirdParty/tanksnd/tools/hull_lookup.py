"""Reference lookup of the hull BEM directivity tables (tank_hull_model/bem/tables/directivity.json).

tank_hull_model has no lookup code of its own; its bem/README.md 3 ("UE での使い方") gives the
rule in words. This file writes that rule down once, and the C++ HullDirectivity
(src/hull.cpp) follows it line by line (tests/test_hull.cpp compares the two).

Rule
  direction  listener (vehicle frame, m) seen from the observation centre (turret axis X = -1.3,
             Y = 0, Z = 0): azimuth atan2(y, x) in [0, 360) (0 = forward, 90 = left), elevation
             atan2(z, horizontal) clamped to [0, 90] deg.
  az, el     bilinear: azimuth periodic on the 10-deg grid, elevation on 0 5 10 20 30 45 60 75 90.
  turret     angles 0 / 90 / 180 / 270 (90 = turned left), periodic linear interpolation.
             Bands that were computed at 0 and 180 only (25, 40, 50, 80, 100 Hz): the value at
             90 (270) = value at 0 for that band + the 90 (270) correction A90 - A0 of the bands
             computed at 90 (31.5, 63, 125 Hz), interpolated linearly in log f and held at the ends.
             Bands computed at 0 only (160, 200, 250 Hz): the turret-0 value at every angle
             (README 4). Everything else: as computed.
  frequency  band values at the band centres (25 .. 250 Hz). Gain on any frequency f:
             f <= 20 Hz: 0 dB; 20 .. 25 Hz: linear in log f from 0 dB to the 25 Hz value;
             25 .. 250: linear in log f between band centres; above 250: the 250 Hz value (README 3).
The table A (tank / bare rigid ground) is used, as the README says for UE; the ground itself is
the propagation model's.
"""
import os
import json
from pathlib import Path

import numpy as np

TABLE = Path(os.environ.get("TANKSND_PY_ROOT", "/mnt/project-files")) / "tank_hull_model/bem/tables/directivity.json"
SOURCES = Path(os.environ.get("TANKSND_PY_ROOT", "/mnt/project-files")) / "tank_hull_model/out/sources.json"
AXIS_X = -1.300
TURRETS = [0, 90, 180, 270]


class Hull:
    def __init__(self, table=None):
        d = json.loads(Path(table or TABLE).read_text(encoding="utf-8"))
        self.az = np.array(d["az_obs_deg"], float)
        self.el = np.array(d["el_obs_deg"], float)
        self.bands = np.array(d["bands_hz"], float)
        self.names = list(d["sources"])
        nb, ns = len(self.bands), len(self.names)
        raw = np.full((4, nb, ns, len(self.az), len(self.el)), np.nan)
        have = np.zeros((4, nb), bool)
        for key, t in d["data"].items():
            ta = int(key[6:9])
            b = float(key.split("_band")[1])
            ti, bi = TURRETS.index(ta), int(np.argmin(abs(self.bands - b)))
            for si, n in enumerate(self.names):
                raw[ti, bi, si] = np.array(t["A_db"][n], float)
            have[ti, bi] = True
        self.raw, self.have = raw, have
        self.full = self._complete()

    def _complete(self):
        A = self.raw.copy()
        lb = np.log(self.bands)
        for ti in (1, 3):
            cb = [bi for bi in range(len(self.bands)) if self.have[ti, bi] and self.have[0, bi]]
            delta = np.array([self.raw[ti, bi] - self.raw[0, bi] for bi in cb])        # (nc, ns, az, el)
            lc = lb[cb]
            for bi in range(len(self.bands)):
                if self.have[ti, bi]:
                    continue
                if not self.have[2, bi]:            # computed at 0 only
                    continue
                x = lb[bi]
                if x <= lc[0]:
                    dd = delta[0]
                elif x >= lc[-1]:
                    dd = delta[-1]
                else:
                    j = int(np.searchsorted(lc, x)) - 1
                    w = (x - lc[j]) / (lc[j + 1] - lc[j])
                    dd = delta[j] * (1 - w) + delta[j + 1] * w
                A[ti, bi] = A[0, bi] + dd
        for bi in range(len(self.bands)):
            if not self.have[2, bi]:
                for ti in (1, 2, 3):
                    A[ti, bi] = A[0, bi]
        assert not np.isnan(A).any()
        return A

    @staticmethod
    def direction(L):
        x, y, z = L[0] - AXIS_X, L[1], L[2]
        az = np.degrees(np.arctan2(y, x)) % 360.0
        el = np.degrees(np.arctan2(z, np.hypot(x, y)))
        return az, min(max(el, 0.0), 90.0)

    def band_db(self, src, L, turret_deg):
        si = self.names.index(src)
        az, el = self.direction(L)
        a0 = az / 10.0
        i0 = int(np.floor(a0)) % 36
        i1 = (i0 + 1) % 36
        wa = a0 - np.floor(a0)
        j = int(np.clip(np.searchsorted(self.el, el, side="right") - 1, 0, len(self.el) - 2))
        we = (el - self.el[j]) / (self.el[j + 1] - self.el[j])
        t = (turret_deg % 360.0) / 90.0
        t0 = int(np.floor(t)) % 4
        t1 = (t0 + 1) % 4
        wt = t - np.floor(t)
        out = np.zeros(len(self.bands))
        for ti, w_t in ((t0, 1 - wt), (t1, wt)):
            G = self.full[ti, :, si]
            v = ((G[:, i0, j] * (1 - wa) + G[:, i1, j] * wa) * (1 - we)
                 + (G[:, i0, j + 1] * (1 - wa) + G[:, i1, j + 1] * wa) * we)
            out += w_t * v
        return out

    def gain_db(self, src, L, turret_deg, f):
        b = self.band_db(src, L, turret_deg)
        f = np.asarray(f, float)
        lf = np.log(np.maximum(f, 1e-9))
        lb = np.log(self.bands)
        g = np.interp(lf, lb, b)                         # holds the end values
        lo = (f > 20.0) & (f < self.bands[0])
        g[lo] = b[0] * (lf[lo] - np.log(20.0)) / (lb[0] - np.log(20.0))
        g[f <= 20.0] = 0.0
        return g
