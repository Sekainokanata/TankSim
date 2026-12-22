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
from build123d import Pos, Box, extrude, Location, Plane, mirror, export_step, scale  # noqa
from tiger_hull import hull as H  # noqa
import gmsh  # noqa

def envelope(az):
    tur = H.turret_local()
    TU, GN, OV = H.TU, H.GN, H.OV
    zt = OV.line_of_fire
    x0 = TU.front_x_offset - 80
    x1 = TU.mantlet_front_x
    mant = Pos((x0 + x1) / 2, TU.mantlet_left_extra / 2, zt) * Box(x1 - x0, TU.mantlet_width, TU.mantlet_height)
    # the 10 mm ring gap is closed: the bearing and the seal are behind it, and two large
    # parallel faces 10 mm apart would only spoil the integrals
    foot = Pos(0, 0, OV.hull_height - 5) * extrude(H._turret_plan(0), amount=OV.turret_hull_gap + 5)
    t = H.place_turret({"t": tur["turret_outer"] + mant + foot}, az)["t"]
    body = H.hull_outer() + t + H.mufflers()
    for s in (1, -1):
        body = body + H.running_gear_block(s, True)
        # the idler's track passes about 10 mm under the sponson floor: closed here (a slit
        # that thin only spoils the mesh)
        y0, y1 = H.LH.outer_half_width, H.SS.outer_half_width
        body = body + Pos(-4200, s * (y0 + y1) / 2, 1060) * Box(400, y1 - y0, 160)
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
