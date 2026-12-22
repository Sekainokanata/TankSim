"""glTF export of a part, safe for parts that carry a location of their own.

build123d 0.14 turns the part to the Y-up axes of glTF with
`location *= rotation`, which is location * rotation instead of
rotation * location. A part whose location is not the identity (for example one
made with Pos(...) * Box(...)) then lands turned and displaced in the .glb,
while the .step file is right. The location is changed beforehand so that the
product comes out right; the part itself is left as it was.
"""
from __future__ import annotations

from build123d import Location, Shape
from build123d import export_gltf as _export_gltf

_Y_UP = Location((0, 0, 0), (1, 0, 0), -90)


def export_gltf(shape: Shape, file_path: str, **kw) -> bool:
    """build123d.export_gltf with the axes conversion applied after the location of the part."""
    own = shape.location
    shape.location = _Y_UP * own * _Y_UP.inverse()
    try:
        return _export_gltf(shape, file_path, **kw)
    finally:
        shape.location = own
