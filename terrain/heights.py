"""Heights around Point 174: the elevation model made finer, with the beds, the track and the small relief."""
from __future__ import annotations

import heapq

import numpy as np
from pyproj import Transformer
from scipy import ndimage


class Dem:
    """The elevation model as a smooth surface over the frame of tunisia.yaml (m)."""

    def __init__(self, path, centre, radius: float):
        d = np.load(path)
        self.west, self.north, self.step = float(d["west"]), float(d["north"]), float(d["step"])
        self.centre, self.radius = centre, radius
        self.coeff = ndimage.spline_filter(d["height"].astype("f8"), order=3)
        self.to_deg = Transformer.from_crs("EPSG:32632", "EPSG:4326", always_xy=True)

    def __call__(self, x, y, curved: bool = True) -> np.ndarray:
        x, y = np.asarray(x, float), np.asarray(y, float)
        lon, lat = self.to_deg.transform(x + self.centre[0], y + self.centre[1])
        rows, cols = (self.north - lat) / self.step - 0.5, (lon - self.west) / self.step - 0.5
        z = ndimage.map_coordinates(self.coeff, [rows, cols], order=3, prefilter=False, mode="nearest")
        return z - (x * x + y * y) / (2 * self.radius) if curved else z


def place(centre, latlon) -> tuple[float, float]:
    x, y = Transformer.from_crs("EPSG:4326", "EPSG:32632", always_xy=True).transform(latlon[1], latlon[0])
    return x - centre[0], y - centre[1]


def drainage(z: np.ndarray, cell: float) -> np.ndarray:
    """Area (m2) that drains through each cell: hollows filled, then every cell to its steepest neighbour."""
    rows, cols = z.shape
    filled = z.copy()
    done = np.zeros(z.shape, bool)
    done[0], done[-1], done[:, 0], done[:, -1] = True, True, True, True
    queue = [(filled[i, j], i, j) for i, j in zip(*np.nonzero(done))]
    heapq.heapify(queue)
    to = np.full(z.size, -1)
    order = []
    around = [(i, j) for i in (-1, 0, 1) for j in (-1, 0, 1) if i or j]
    while queue:
        h, i, j = heapq.heappop(queue)
        order.append(i * cols + j)
        for di, dj in around:
            a, b = i + di, j + dj
            if 0 <= a < rows and 0 <= b < cols and not done[a, b]:
                done[a, b] = True
                filled[a, b] = max(z[a, b], h + 1e-5)
                heapq.heappush(queue, (filled[a, b], a, b))
    # steepest way down over the filled ground
    padded = np.pad(filled, 1, constant_values=np.inf)
    best = np.zeros(z.shape)
    target = np.full(z.shape, -1)
    index = np.arange(z.size).reshape(z.shape)
    padded_index = np.pad(index, 1, constant_values=-1)
    for di, dj in around:
        window = (slice(1 + di, 1 + di + rows), slice(1 + dj, 1 + dj + cols))
        drop = (filled - padded[window]) / np.hypot(di, dj)
        better = drop > best
        best[better] = drop[better]
        target[better] = padded_index[window][better]
    to = target.ravel()
    area = np.full(z.size, cell * cell)
    for k in reversed(order):                         # the last ones filled are the highest
        if to[k] >= 0:
            area[to[k]] += area[k]
    return area.reshape(z.shape)


def noise(shape, wavelength: float, cell: float, rng) -> np.ndarray:
    """Even random relief around one wavelength; mean 0, standard deviation 1."""
    f = np.hypot(*np.meshgrid(np.fft.fftfreq(shape[0], cell), np.fft.rfftfreq(shape[1], cell), indexing="ij"))
    band = np.exp(-(np.log(np.maximum(f, 1e-9) * wavelength) / 0.45) ** 2)
    out = np.fft.irfft2(np.fft.rfft2(rng.standard_normal(shape)) * band, s=shape)
    return (out - out.mean()) / out.std()


def smoothstep(x, a: float, b: float):
    t = np.clip((np.asarray(x) - a) / (b - a), 0, 1)
    return t * t * (3 - 2 * t)


def along(line, step: float = 1.0) -> np.ndarray:
    """A polyline rounded at its corners, as points a step apart: x, y."""
    p = np.asarray(line, float)
    s = np.concatenate([[0], np.cumsum(np.hypot(*np.diff(p, axis=0).T))])
    t = np.arange(0, s[-1], step)
    q = np.stack([np.interp(t, s, p[:, k]) for k in (0, 1)], axis=1)
    return np.stack([ndimage.gaussian_filter1d(q[:, k], 18 / step, mode="nearest") for k in (0, 1)], axis=1)
