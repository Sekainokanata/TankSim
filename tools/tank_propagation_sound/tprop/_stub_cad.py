"""Lets the track renderer import tiger_cad without the CAD library.

tiger_cad.running_gear imports build123d names at module level but the
track sound only uses its parameter tables and pure-geometry functions.
This inserts an empty stand-in module; any real CAD call would fail loudly.
"""
import sys
import types


class _Dummy:
    def __init__(self, *a, **k):
        raise RuntimeError("build123d stand-in: CAD geometry is not available here")


def install():
    if "build123d" in sys.modules:
        return
    try:                       # the real library wins where it is installed (PC)
        import build123d  # noqa: F401
        return
    except ImportError:
        pass
    m = types.ModuleType("build123d")
    for name in ("Align", "Axis", "Box", "Circle", "Cylinder", "Part", "Plane", "Polygon",
                 "Pos", "Rectangle", "Rot", "extrude", "revolve"):
        setattr(m, name, _Dummy)
    sys.modules["build123d"] = m
