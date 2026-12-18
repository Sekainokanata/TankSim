"""Acoustic envelope for the BEM: hull outer surface, turret outer (with cupola),
a filled mantlet block, mufflers and the two running-gear blocks, all mirrored
about the ground plane Z = 0 (rigid ground by the image method) and fused into
one closed solid. The gun barrel and muzzle brake are left out (thin, see README).
Writes mesh/envelope_azXXX.step (metres) and mesh/envelope_azXXX_hYYY.msh.
Usage: python geometry.py [az ...]"""
import sys
from pathlib import Path
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "cad"))
from build123d import Pos, Box, Location, Plane, mirror, export_step, scale  # noqa
from tiger_hull import hull as H  # noqa
import gmsh  # noqa

def envelope(az):
    tur = H.turret_local()
    TU, GN, OV = H.TU, H.GN, H.OV
    xt, zt = GN.trunnion_x_offset, OV.line_of_fire
    x0 = TU.front_x_offset - 80
    x1 = TU.front_x_offset + TU.mantlet_thickness + 40
    mant = Pos((x0 + x1) / 2, TU.mantlet_left_extra / 2, zt) * Box(x1 - x0, TU.mantlet_width, TU.mantlet_height)
    t = H.place_turret({"t": tur["turret_outer"] + mant}, az)["t"]
    body = H.hull_outer() + t + H.mufflers()
    for s in (1, -1):
        body = body + H.running_gear_block(s, True)
    full = body + mirror(body, about=Plane.XY)
    return scale(full, 1e-3)

def mesh(step, h, out, refine_pts=(), h_near=0.03, d_near=0.06, sphere_r=None):
    """Triangulate the envelope with element size h; within d_near of each point
    in refine_pts (and of its ground image) the size drops to h_near, growing
    back to h at a distance of 2h (size about half the distance). sphere_r: mesh an OCC sphere instead (tests)."""
    gmsh.initialize(); gmsh.option.setNumber("General.Terminal", 0)
    if sphere_r:
        gmsh.model.occ.addSphere(0, 0, 0, sphere_r)
    else:
        gmsh.model.occ.importShapes(str(step))
    tags = []
    for p in refine_pts:
        for zs in ((1, -1) if not sphere_r else (1,)):
            tags.append(gmsh.model.occ.addPoint(p[0], p[1], zs * p[2]))
    gmsh.model.occ.synchronize()
    gmsh.option.setNumber("Mesh.MeshSizeMax", h)
    gmsh.option.setNumber("Mesh.MeshSizeMin", min(h / 4, h_near))
    gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", 0)
    gmsh.option.setNumber("Mesh.MeshSizeExtendFromBoundary", 0)
    if tags:
        f = gmsh.model.mesh.field
        fd = f.add("Distance"); f.setNumbers(fd, "PointsList", tags)
        ft = f.add("Threshold"); f.setNumber(ft, "InField", fd)
        f.setNumber(ft, "SizeMin", h_near); f.setNumber(ft, "SizeMax", h)
        f.setNumber(ft, "DistMin", d_near); f.setNumber(ft, "DistMax", 2 * h)
        fc = f.add("Constant"); f.setNumber(fc, "VIn", h)
        fm = f.add("Min"); f.setNumbers(fm, "FieldsList", [ft, fc])
        f.setAsBackgroundMesh(fm)
    gmsh.option.setNumber("Mesh.Algorithm", 6)
    gmsh.model.mesh.generate(2)
    gmsh.option.setNumber("Mesh.MshFileVersion", 2.2)
    gmsh.write(str(out)); gmsh.finalize()

if __name__ == "__main__":
    azs = [int(a) for a in sys.argv[1:]] or [0]
    for az in azs:
        st = HERE / "mesh" / f"envelope_az{az:03d}.step"
        export_step(envelope(az), str(st))
        print("wrote", st)
