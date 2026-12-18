"""Source directivity in the vehicle frame (design doc 8.2 will replace this
with BEM tables).  All values are magnitude gains (linear), shape (..., nf).

kinds
  omni    : 1
  pipe    : open pipe end of radius a, axis n.  Front half: baffled-piston
            pattern 2 J1(ka sin t)/(ka sin t) (an unflanged pipe is a bit
            broader; ESTIMATE).  Rear half: falls from the 90 deg value to the
            floor in proportion to (ka)^2 (Levine-Schwinger: rear/front ratio
            grows with ka; ESTIMATE of the shape, not of the numbers).
  piston  : same formula, used for the engine-deck grilles (flat opening
            facing up), floor deeper because the deck blocks the rear.
"""
from __future__ import annotations

import numpy as np
from scipy.special import j1


def _piston(x):
    x = np.maximum(np.abs(x), 1e-9)
    return np.abs(2 * j1(x) / x)


def gain(kind, axis_world, dir_world, f, c, radius=0.0, floor_db=-20.0):
    """axis_world: (3,) or (nt,3) radiation axis; dir_world: (nt,3) unit vector
    from source towards the receiver.  Returns (nt, nf)."""
    f = np.asarray(f, float)
    d = np.atleast_2d(dir_world)
    if kind == "omni":
        return np.ones((d.shape[0], f.size))
    n = np.atleast_2d(axis_world)
    n = n / np.linalg.norm(n, axis=-1, keepdims=True)
    cos_t = np.clip(np.sum(n * d, axis=-1), -1, 1)            # (nt,)
    sin_t = np.sqrt(1 - cos_t ** 2)
    ka = 2 * np.pi * f / c * radius                           # (nf,)
    front = _piston(ka[None, :] * sin_t[:, None])
    side = _piston(ka)[None, :]                               # value at 90 deg
    fl = 10 ** (floor_db / 20)
    rear_depth = np.clip(ka ** 2, 0, 1)[None, :]              # 0 at low ka
    rear_end = side * (1 - rear_depth) + fl * rear_depth
    w = np.clip(-cos_t, 0, 1)[:, None]                        # 0 at 90 deg, 1 at 180
    rear = side * (1 - w) + rear_end * w
    g = np.where(cos_t[:, None] >= 0, front, rear)
    return np.maximum(g, fl)
