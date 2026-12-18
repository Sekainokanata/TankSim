"""Simple two-ear listener for the offline WAVs only (Steam Audio's HRTF does
this in the game; do NOT port).

Ears sit at +-a along the listener's left axis, so the time difference comes
out of the geometry (about 2a sin(theta)/c; Woodworth's (a/c)(theta+sin theta)
is up to 1.5x larger at 90 deg, ESTIMATE accepted for listening).
Head shadow: Brown & Duda (1998) one-pole/one-zero
    H = (1 + i a w / (2 w0)) / (1 + i w / (2 w0)),  w0 = c / a
    alpha(theta) = (1 + amin/2) + (1 - amin/2) cos(theta / theta_min * 180 deg)
theta = angle between the source direction and the ear's outward axis.
"""
from __future__ import annotations

import numpy as np


def shadow(theta, f, c, a=0.0875, alpha_min=0.1, theta_min_deg=150.0):
    """theta: (nt,) radians from the ear axis; returns complex (nt, nf)."""
    w = 2 * np.pi * np.asarray(f, float)[None, :]
    w0 = c / a
    al = (1 + alpha_min / 2) + (1 - alpha_min / 2) * np.cos(np.minimum(theta, np.radians(theta_min_deg))[:, None] / np.radians(theta_min_deg) * np.pi)
    return (1 + 1j * al * w / (2 * w0)) / (1 + 1j * w / (2 * w0))
