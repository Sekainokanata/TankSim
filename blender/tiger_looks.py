"""Looks of the parts in Blender: which faces are outside, texture coordinates of the atlas, plain materials.

Used by assemble_tiger131.py. Reads cad/out/vehicle/looks.json, which cad/build_vehicle.py writes from
cad/params/looks.yaml. The full surface (paint, markings, dust) is cad/looks/surface.hlsl; the materials
made here only carry the name and the ground colour of the look into the glb.
"""
from __future__ import annotations

import math

import bpy
from mathutils import Matrix, Vector
from mathutils.bvhtree import BVHTree

RAYS = 32
SEES_SKY = 0.08             # share of the rays that must get away from a face that counts as outside
FAR = 30.0


def material(name: str, looks: dict) -> bpy.types.Material:
    mat = bpy.data.materials.get(name)
    if mat is None:
        look = looks["looks"][name]
        mat = bpy.data.materials.new(name)
        mat.use_nodes = True
        # find by type: the default node name is translated in non-English UIs
        bsdf = next(n for n in mat.node_tree.nodes if n.bl_idname == "ShaderNodeBsdfPrincipled")
        sock = {s.identifier: s for s in bsdf.inputs}
        colour = (*look["vectors"]["colour_a"], 1)
        sock["Base Color"].default_value = colour
        sock["Metallic"].default_value = look["scalars"]["metal"]
        sock["Roughness"].default_value = look["scalars"]["rough"]
        mat.diffuse_color = colour
    return mat


def _directions(n: int) -> list[Vector]:
    """Even directions on the sphere."""
    out = []
    for k in range(n):
        z = 1 - (2 * k + 1) / n
        a = k * math.pi * (3 - math.sqrt(5))
        out.append(Vector((math.sqrt(1 - z * z) * math.cos(a), math.sqrt(1 - z * z) * math.sin(a), z)))
    return out


class Outside:
    """Whether a face can see the sky (or the ground), with all hatches shut."""

    def __init__(self, solids: list[tuple[bpy.types.Mesh, Matrix]]):
        verts, faces = [], []
        for mesh, m in solids:
            base = len(verts)
            verts += [m @ v.co for v in mesh.vertices]
            faces += [[base + k for k in p.vertices] for p in mesh.polygons]
        self.tree = BVHTree.FromPolygons(verts, faces)
        self.rays = _directions(RAYS * 2)

    def __call__(self, corners: list[Vector], normal: Vector, area: float) -> bool:
        mid = sum(corners, Vector()) / len(corners)
        points = [mid] if area < 0.004 else [mid] + [c.lerp(mid, 0.45) for c in corners[:4]]
        rays = [d for d in self.rays if d.dot(normal) > 0.1]
        for p in points:
            start = p + normal * 0.0008
            free = sum(self.tree.ray_cast(start, d, FAR)[0] is None for d in rays)
            if free > SEES_SKY * len(rays):
                return True
        return False


def dress(mesh: bpy.types.Mesh, look: str, family: str | None, place: Matrix, looks: dict, outside: Outside) -> dict:
    """Material of every face and, for the parts of the atlas, the texture coordinates.

    place: part -> vehicle, for the hull, the turret and its bin (each of their painted parts exists once)."""
    inside = looks["inside"]
    whole = family in looks["in_place"]
    turn = place.to_3x3()
    slots, index, uv_needed = [], [], False
    for p in mesh.polygons:
        name = look
        if "zone" in look:
            corners = [place @ mesh.vertices[k].co for k in p.vertices]
            mid = sum(corners, Vector()) / len(corners)
            normal = (turn @ p.normal).normalized()
            if look == "camo+zone" and outside(corners, normal, p.area):
                name = "camo"
            elif family == "turret":
                name = "ivory"
            else:
                front = mid.x + normal.x * 0.02 > inside["firewall_x"] / 1000
                name = "ivory" if front and mid.z + normal.z * 0.01 > inside["ivory_above_z"] / 1000 else "primer"
        if name not in slots:
            slots.append(name)
        index.append(slots.index(name))
    for name in slots:
        mesh.materials.append(material(name, looks))
        uv_needed |= looks["looks"][name]["scalars"]["atlas"] > 0
    mesh.polygons.foreach_set("material_index", index)
    if uv_needed:
        _atlas(mesh, family, place if whole else Matrix(), looks["atlas"])
    return {name: index.count(k) for k, name in enumerate(slots)}


def _atlas(mesh: bpy.types.Mesh, family: str, place: Matrix, atlas: dict) -> None:
    """Every face goes to the chart that it faces most (see cad/tiger_cad/looks.py)."""
    charts = [c for c in atlas["charts"].values() if c["family"] == family]
    size = atlas["size_mm"]
    turn = place.to_3x3()
    axes = [(Vector(c["from"]), Vector(c["right"]), Vector(c["up"]), c) for c in charts]
    layer = mesh.uv_layers.new(name="atlas")
    uv = [0.0] * (2 * len(mesh.loops))
    points = [place @ v.co * 1000 for v in mesh.vertices]
    for p in mesh.polygons:
        n = turn @ p.normal
        _, right, up, c = max(axes, key=lambda a: a[0].dot(n))
        for k in p.loop_indices:
            q = points[mesh.loops[k].vertex_index]
            a = c["at"][0] + (q.dot(right) - c["low"][0]) * c["scale"]
            b = c["at"][1] + (c["low"][1] + c["size"][1] - q.dot(up)) * c["scale"]
            uv[2 * k], uv[2 * k + 1] = a / size, 1 - b / size
    layer.data.foreach_set("uv", uv)
