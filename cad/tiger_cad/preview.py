"""Off-screen previews with a depth buffer (VTK, see requirements.txt).
Used for assemblies that are too deep for the painter's
algorithm of matplotlib in build.py."""
from __future__ import annotations

from pathlib import Path

import numpy as np
import vtk
from vtk.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray


def _polydata(shape, tol: float):
    verts, tris = shape.tessellate(tol, 0.25)
    v = np.array([(p.X, p.Y, p.Z) for p in verts], dtype=np.float32)
    t = np.array(tris, dtype=np.int64)
    pd = vtk.vtkPolyData()
    pts = vtk.vtkPoints()
    pts.SetData(numpy_to_vtk(v, deep=True))
    cells = vtk.vtkCellArray()
    c = np.hstack([np.full((len(t), 1), 3, dtype=np.int64), t]).ravel()
    cells.SetCells(len(t), numpy_to_vtkIdTypeArray(c, deep=True))
    pd.SetPoints(pts)
    pd.SetPolys(cells)
    n = vtk.vtkPolyDataNormals()
    n.SetInputData(pd)
    n.SetFeatureAngle(30)
    n.SplittingOn()
    n.Update()
    return n.GetOutput()


class Scene:
    """Meshes are made once per part and shared by its instances."""

    def __init__(self, shapes: dict, tol: float = 0.4):
        self.meshes = {k: _polydata(s, tol) for k, s in shapes.items()}

    def render(self, items, path: Path, view=(1.0, -1.4, 0.7), up=(0, 0, 1), size=(1500, 1000),
               clip=(), zoom=1.0, focus=None, height=None, eye=None, angle=50.0) -> None:
        """items: (part, 4x4 matrix, rgb, opacity). view: direction from the
        model to the camera. clip: (origin, normal) planes, the side of the
        normal is kept; items with a fifth field True are not clipped.
        eye: picture in perspective from this point towards focus, angle degrees high."""
        ren = vtk.vtkRenderer()
        ren.SetBackground(1, 1, 1)
        planes = []
        for o, n in clip:
            p = vtk.vtkPlane()
            p.SetOrigin(*o)
            p.SetNormal(*n)
            planes.append(p)
        for it in items:
            part, m, rgb, alpha = it[:4]
            mp = vtk.vtkPolyDataMapper()
            mp.SetInputData(self.meshes[part])
            if not (len(it) > 4 and it[4]):
                for p in planes:
                    mp.AddClippingPlane(p)
            a = vtk.vtkActor()
            a.SetMapper(mp)
            mat = vtk.vtkMatrix4x4()
            for i in range(4):
                for j in range(4):
                    mat.SetElement(i, j, float(m[i][j]))
            a.SetUserMatrix(mat)
            q = a.GetProperty()
            q.SetColor(*rgb)
            q.SetOpacity(alpha)
            q.SetAmbient(0.25)
            q.SetDiffuse(0.75)
            q.SetSpecular(0.15)
            back = vtk.vtkProperty()
            back.SetColor(*[0.55 * c for c in rgb])
            back.SetAmbient(0.5)
            a.SetBackfaceProperty(back)
            ren.AddActor(a)
        cam = ren.GetActiveCamera()
        cam.ParallelProjectionOn()
        b = ren.ComputeVisiblePropBounds()
        f = focus or [(b[0] + b[1]) / 2, (b[2] + b[3]) / 2, (b[4] + b[5]) / 2]
        d = np.array(view, float)
        d /= np.linalg.norm(d)
        cam.SetFocalPoint(*f)
        cam.SetPosition(*(np.array(f) + 3000 * d))
        cam.SetViewUp(*up)
        ren.ResetCamera()
        cam.Zoom(1.35 * zoom)
        if height:
            cam.SetFocalPoint(*f)
            cam.SetPosition(*(np.array(f) + 3000 * d))
            cam.SetParallelScale(height / 2)
        if eye:
            cam.ParallelProjectionOff()
            cam.SetPosition(*eye)
            cam.SetFocalPoint(*focus)
            cam.SetViewAngle(angle)
        ren.ResetCameraClippingRange()
        if eye:
            cam.SetClippingRange(20, 9000)
        win = vtk.vtkRenderWindow()
        win.SetOffScreenRendering(1)
        win.SetMultiSamples(4)
        win.SetSize(*size)
        win.AddRenderer(ren)
        win.Render()
        w2i = vtk.vtkWindowToImageFilter()
        w2i.SetInput(win)
        w2i.ReadFrontBufferOff()
        w2i.Update()
        wr = vtk.vtkPNGWriter()
        wr.SetFileName(str(path))
        wr.SetInputConnection(w2i.GetOutputPort())
        wr.Write()
        win.Finalize()
