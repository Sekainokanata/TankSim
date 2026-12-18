"""Shaded preview images of the hull assembly (matplotlib, no GPU)."""
from __future__ import annotations

import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import trimesh
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

OUT = Path(__file__).resolve().parent.parent / "out"
PARTS = {"hull_outer_envelope": "#8a8f7a", "turret_outer_az{a:03d}": "#9a9f88",
         "mantlet_az{a:03d}": "#7d8270", "barrel_az{a:03d}": "#6b6f60",
         "muzzle_brake_az{a:03d}": "#55594c", "mufflers": "#5b4a3a",
         "running_gear_block_L": "#444444", "running_gear_block_R": "#444444"}


def load(angle):
    meshes = []
    for name, col in PARTS.items():
        f = OUT / "stl" / (name.format(a=angle) + ".stl")
        if f.exists():
            meshes.append((trimesh.load(f), col))
    return meshes


def render(angle, elev, azim, fname, title):
    fig = plt.figure(figsize=(10, 6), dpi=110)
    ax = fig.add_subplot(111, projection="3d")
    light = np.array([0.4, 0.3, 0.85]); light /= np.linalg.norm(light)
    for m, col in load(angle):
        v = m.vertices / 1000.0
        tri = v[m.faces]
        n = m.face_normals
        shade = 0.35 + 0.65 * np.clip(n @ light, 0, 1)
        base = np.array(matplotlib.colors.to_rgb(col))
        cols = np.clip(base[None, :] * shade[:, None] * 1.25, 0, 1)
        ax.add_collection3d(Poly3DCollection(tri, facecolors=cols, edgecolors="none"))
    ax.set_xlim(-5.3, 3.6); ax.set_ylim(-4.45, 4.45); ax.set_zlim(0, 3.2)
    ax.set_box_aspect((8.9, 8.9, 3.2))
    ax.view_init(elev=elev, azim=azim)
    ax.set_xlabel("X [m]"); ax.set_ylabel("Y [m]"); ax.set_zlabel("Z [m]")
    ax.set_title(title)
    (OUT / "previews").mkdir(exist_ok=True)
    fig.savefig(OUT / "previews" / fname, bbox_inches="tight")
    plt.close(fig)


if __name__ == "__main__":
    a = int(sys.argv[1]) if len(sys.argv) > 1 else 0
    render(a, 20, -60, f"hull_34_az{a:03d}.png", f"Tiger 131 hull + turret (turret {a} deg)")
    render(a, 0, -90, f"hull_side_left_az{a:03d}.png", "left side")
    render(a, 90, -90, f"hull_top_az{a:03d}.png", "top")
    render(a, 0, 0, f"hull_front_az{a:03d}.png", "front")
