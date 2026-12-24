"""Puts the photographed materials of data/polyhaven (fetch_materials.py) in the place of the calculated ones.

    python use_materials.py      after make_ground.py and make_plants.py -> out/ground, out/plants, out/photo

Ground: same names and layout as make_ground.py, brought to its mean colour, so that the colours of the satellite stay.
Models: grass_photo_*, bush_*, stone_* as in make_plants.py, now with a UV for out/photo/<picture>_color.png (alpha: the leaf)
and, for the stones, _normal.png (UE: green down). To go back to the calculated ones run make_ground.py and make_plants.py again
and delete out/photo and out/plants/grass_photo_*. The scanned stones with fewer triangles are kept in scans/; to thin them
out anew delete that folder and pip install bpy.
"""
from __future__ import annotations

import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
import yaml
from PIL import Image
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

from build_terrain import to_srgb
from make_plants import Mesh

HERE = Path(__file__).parent
DATA, OUT = HERE / "data/polyhaven", HERE / "out"
LIMESTONE = np.array([0.47, 0.435, 0.355])                   # as in ue/stone.hlsl
KINDS = {5121: "u1", 5123: "<u2", 5125: "<u4", 5126: "<f4"}
WIDTH = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4}


def linear(image: Image.Image) -> np.ndarray:
    v = np.asarray(image.convert("RGB"), np.float32) / 255
    return np.where(v <= 0.04045, v / 12.92, ((v + 0.055) / 1.055) ** 2.4)


def level(normal: np.ndarray) -> np.ndarray:
    """x and y brought to the middle: those of gravel_ground_01 are shifted by 0.44 (its z is not), and all of the track would lie in the shade."""
    n = normal[..., :2].astype(np.float32)
    return np.clip(n - n.mean(axis=(0, 1)) + 127.5, 0, 255).round().astype(np.uint8)


def ground(job) -> str:
    kind, entry = job
    name = entry["asset"]
    info = OUT / "ground" / f"{kind}.json"
    mean = np.array(json.loads(info.read_text())["mean"])
    color = linear(Image.open(DATA / name / f"{name}_color.jpg"))
    for _ in range(3):                                       # what is cut off at white is given to the rest
        color = np.minimum(color * (mean / color.mean(axis=(0, 1))), 0.9)
    normal = np.asarray(Image.open(DATA / name / f"{name}_normal.jpg").convert("RGB"))
    rough = np.asarray(Image.open(DATA / name / f"{name}_rough.jpg").convert("L"))
    Image.fromarray(to_srgb(color)).save(OUT / "ground" / f"{kind}_color.png")
    Image.fromarray(np.dstack([level(normal), np.maximum(rough, 140)])).save(OUT / "ground" / f"{kind}_shape.png")
    info.write_text(json.dumps({"side": entry["side"], "mean": mean.tolist(), "from": f"https://polyhaven.com/a/{name}"}))
    return f"{kind}: {name}"


def parts(name: str) -> dict[str, dict]:
    """The meshes of a model: points (z up, m, each round its own origin), normals, uv, triangles."""
    folder = DATA / name
    doc = json.loads((folder / f"{name}.gltf").read_text())
    blobs = [(folder / b["uri"]).read_bytes() for b in doc["buffers"]]

    def read(k):
        a = doc["accessors"][k]
        v = doc["bufferViews"][a["bufferView"]]
        n, kind = WIDTH[a["type"]], np.dtype(KINDS[a["componentType"]])
        if v.get("byteStride", n * kind.itemsize) != n * kind.itemsize:
            raise RuntimeError(f"{name}: mixed buffers")
        out = np.frombuffer(blobs[v["buffer"]], kind, a["count"] * n, v.get("byteOffset", 0) + a.get("byteOffset", 0))
        return out.reshape(-1, n) if n > 1 else out
    up = lambda q: np.stack([q[:, 0], -q[:, 2], q[:, 1]], axis=1).astype(float)
    out = {}
    for node in doc["nodes"]:
        if "mesh" not in node:
            continue
        p, n, uv, t, count = [], [], [], [], 0
        for part in doc["meshes"][node["mesh"]]["primitives"]:
            a = part["attributes"]
            p.append(up(read(a["POSITION"])))
            n.append(up(read(a["NORMAL"])))
            uv.append(read(a["TEXCOORD_0"]).astype(float))
            t.append(read(part["indices"]).reshape(-1, 3).astype(int) + count)
            count += len(p[-1])
        out[node["name"].removeprefix(name + "_").removesuffix("_LOD0")] = dict(zip("pnut", map(np.concatenate, (p, n, uv, t))))
    return out


def thin(name: str, part: dict, most: int) -> dict:
    """Fewer triangles, the same picture on them."""
    kept = HERE / "scans" / f"{name}_{most}.npz"
    if kept.exists():
        return dict(np.load(kept))
    import bpy
    mesh = bpy.data.meshes.new("stone")
    # one point where the scan has several with the same place, or the surface would tear along the edges of the picture
    place, back = np.unique(part["p"].round(6), axis=0, return_inverse=True)
    t = back.reshape(-1)[part["t"]]
    keep = (t[:, 0] != t[:, 1]) & (t[:, 1] != t[:, 2]) & (t[:, 0] != t[:, 2])
    mesh.from_pydata(place.tolist(), [], t[keep].tolist())
    layer = mesh.uv_layers.new(name="UVMap")
    layer.data.foreach_set("uv", part["u"][part["t"][keep].reshape(-1)].astype("f4").reshape(-1))
    mesh.shade_smooth()
    thing = bpy.data.objects.new("stone", mesh)
    bpy.context.scene.collection.objects.link(thing)
    change = thing.modifiers.new("thin", "DECIMATE")
    change.ratio, change.use_collapse_triangulate = min(1.0, most / keep.sum()), True
    done = thing.evaluated_get(bpy.context.evaluated_depsgraph_get()).to_mesh()
    get = lambda source, key, n, kind="f4": (lambda a: (source.foreach_get(key, a), a.reshape(-1, n) if n > 1 else a)[1])(np.empty(len(source) * n, kind))
    corner = get(done.loops, "vertex_index", 1, "i4")
    points, normals = get(done.vertices, "co", 3)[corner], get(done.corner_normals, "vector", 3)
    uv = get(done.uv_layers[0].data, "uv", 2)
    whole, index = np.unique(np.concatenate([points, normals, uv], axis=1).round(5), axis=0, return_inverse=True)
    bpy.data.objects.remove(thing)
    out = {"p": whole[:, :3], "n": whole[:, 3:6], "u": whole[:, 6:], "t": index.reshape(-1, 3).astype("i4")}
    kept.parent.mkdir(exist_ok=True)
    np.savez_compressed(kept, **out)
    return out


def fewer(part: dict, most: int, rng) -> dict:
    """Leaves left out by chance, the others larger by as much; stems and what hangs together in large pieces stay."""
    n, t = len(part["p"]), part["t"]
    links = coo_matrix((np.ones(2 * len(t)), (t[:, [0, 1]].T.reshape(-1), t[:, [1, 2]].T.reshape(-1))), shape=(n, n))
    count, of = connected_components(links, directed=False)
    size = np.bincount(of[t[:, 0]], minlength=count)
    small = size <= 40
    share = np.clip((most - size[~small].sum()) / max(size[small].sum(), 1), 0.05, 1.0)
    keep = ~small | (rng.random(count) < share)
    middle = np.stack([np.bincount(of, part["p"][:, k], count) for k in range(3)], axis=1) / np.bincount(of, minlength=count)[:, None]
    grow = np.where(small, min(share ** -0.5, 2.0), 1.0)[of][:, None]
    return part | {"p": middle[of] + (part["p"] - middle[of]) * grow, "t": t[keep[of[t[:, 0]]]]}


def models() -> dict:
    (OUT / "photo").mkdir(parents=True, exist_ok=True)
    made, rng = {}, np.random.default_rng(5)

    def leaves(name: str, picture: str, chosen: list, spread: float, light: float) -> None:
        """Several plants side by side; light: how much the normals look up, as on a full stand."""
        m, uv = Mesh(), []
        top = max(np.ptp(part["p"][part["t"].reshape(-1), 2]) for part in chosen)
        for part in chosen:
            used, t = np.unique(part["t"], return_inverse=True)
            part = {k: part[k][used] for k in "pnu"} | {"t": t.reshape(-1, 3)}
            a, own = rng.uniform(0, 2 * np.pi), rng.random()
            turn = np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])
            p = part["p"] @ turn.T + [*rng.uniform(-spread, spread, 2), -0.01]
            n = (1 - light) * part["n"] @ turn.T * np.where((part["n"] @ turn.T)[:, 2:] < 0, -1, 1) + [0, 0, light]
            n /= np.linalg.norm(n, axis=1, keepdims=True)
            m.add(p, n, np.stack([np.zeros(len(p)), np.full(len(p), own), np.clip(p[:, 2] / top, 0, 1)], axis=1), part["t"])
            uv.append(part["u"])
        made[name] = m.write(name, np.concatenate(uv)) | {"picture": picture}

    def leaf_picture(name: str, picture: str, side: int) -> None:
        folder = DATA / name
        color = Image.open(folder / f"textures/{name}_diff_2k.jpg").convert("RGB")
        color.putalpha(Image.open(folder / f"{name}_alpha.png").convert("L").resize(color.size))
        color.resize((side, side), Image.LANCZOS).save(OUT / "photo" / f"{picture}_color.png")

    a, b = parts("grass_medium_01"), parts("grass_medium_02")
    leaves("grass_photo_0", "grass_a", [a[k] for k in ("tall_a", "tall_b", "tall_c")], 0.16, 0.6)
    leaves("grass_photo_1", "grass_b", [fewer(b[k], 450, rng) for k in ("a", "c")], 0.14, 0.6)
    leaf_picture("grass_medium_01", "grass_a", 2048)
    leaf_picture("grass_medium_02", "grass_b", 1024)
    c = parts("wild_rooibos_bush")
    leaves("bush_0", "bush", [fewer(c["a"], 2200, rng)], 0.0, 0.4)
    leaves("bush_1", "bush", [fewer(c["b"], 1200, rng), fewer(c["c"], 900, rng)], 0.05, 0.4)
    leaf_picture("wild_rooibos_bush", "bush", 2048)

    stones, boulder, rocks = (parts(n) for n in ("namaqualand_stones_01", "namaqualand_boulder_05", "rock_moss_set_01"))
    for k, (part, picture, most) in enumerate(((stones["a"], "stones", 500), (stones["c"], "stones", 500), (stones["e"], "stones", 500),
                                               (boulder["namaqualand_boulder_05"] if "namaqualand_boulder_05" in boulder else next(iter(boulder.values())), "boulder", 2500),
                                               (rocks["rock03"], "rocks", 2500))):
        q = thin(f"stone_{k}", part, most)
        low, high = q["p"].min(axis=0), q["p"].max(axis=0)
        q["p"] = (q["p"] - [*(low + high)[:2] / 2, low[2]]) * (0.5 / (high - low)[:2].max())
        q["p"][:, 2] -= 0.22 * q["p"][:, 2].max()            # a part of it lies in the soil
        m = Mesh()
        m.add(q["p"], q["n"], np.tile([0.0, rng.random(), 0.5], (len(q["p"]), 1)), q["t"])
        made[f"stone_{k}"] = m.write(f"stone_{k}", q["u"]) | {"picture": picture}
    for name, picture in (("namaqualand_stones_01", "stones"), ("namaqualand_boulder_05", "boulder"), ("rock_moss_set_01", "rocks")):
        color = linear(Image.open(DATA / name / f"textures/{name}_diff_2k.jpg").resize((1024, 1024), Image.LANCZOS))
        grey = color.mean(axis=-1, keepdims=True)
        color = 0.2 * color / color.mean(axis=(0, 1)) + 0.8 * grey / grey.mean()          # pale limestone, not the moss and sandstone of the originals
        Image.fromarray(to_srgb(np.clip(0.9 * LIMESTONE * color ** 0.8, 0, 0.75))).save(OUT / "photo" / f"{picture}_color.png")
        normal = np.asarray(Image.open(DATA / name / f"textures/{name}_nor_gl_2k.jpg").convert("RGB").resize((1024, 1024), Image.LANCZOS)).copy()
        normal[..., 1] = 255 - normal[..., 1]
        Image.fromarray(normal).save(OUT / "photo" / f"{picture}_normal.png")
    (OUT / "photo/models.json").write_text(json.dumps({k: v["picture"] for k, v in made.items()}, indent=1))
    return made


def main() -> None:
    materials = yaml.safe_load((HERE / "tunisia.yaml").read_text(encoding="utf-8"))["materials"]
    with ProcessPoolExecutor(4) as pool:
        for line in pool.map(ground, materials["ground"].items()):
            print(line)
    print(json.dumps(models(), indent=1))


if __name__ == "__main__":
    main()
