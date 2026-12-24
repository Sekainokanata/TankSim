"""Clearance of the moving parts of Tiger 131: the gun over the hull at every traverse and elevation, and the
running tracks and road wheels under the hull and its fittings.

usage: python check_clearance.py [output_dir] [--gun] [--track <file>...]
Run build_vehicle.py first. The track files are written by sim/drive_check (event shape=<file>), so that the
shapes are those of the game (TigerDrive.cpp); without files the wheels are only moved between their limits.

Writes output_dir/clearance/:
  gun.json      lowest elevation without contact for every degree of traverse, and what is met there
                (the angles go also into params/gun_floor.json, from where build_rig.py takes them)
  track.json    parts met by the links, wheels and arms, with the deepest pose of each pair
  report.md
"""
from __future__ import annotations

import argparse
import json
import time
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
import yaml
from build123d import import_step
from manifold3d import Manifold, Mesh

import build_rig as br
from tiger_cad import layout as lo
from tiger_cad import turret as tu

TOUCH = 25.0            # mm3: less is the error of the meshes
GRAZE = 3.5             # mm of height: the mantlet over the studs on the roof at full depression, less than the CAD is sure of
ANTENNA = ("fit_antenna", "fit_antenna_post", "fit_antenna_base")     # bends out of the way (Antenna.cpp), reported apart
EXTERNAL = ("turret_gun_tube", "turret_gun_jacket", "turret_sleeve_tube", "turret_mantlet", "turret_muzzle_brake")
MESHES = [(0.4, 0.25), (0.15, 0.12), (0.05, 0.12), (0.2, 0.3), (1.0, 0.4)]      # tolerances tried in turn
FLOOR = Path(__file__).resolve().parent / "params/gun_floor.json"
_S: dict = {}


# ------------------------------------------------------------------ meshes --

def weld(v: np.ndarray, t: np.ndarray) -> Manifold | None:
    for digits in (4, 3, 2):                             # join the faces along their common edges
        _, first, idx = np.unique(v.round(digits), axis=0, return_index=True, return_inverse=True)
        w = idx.ravel()[t]
        w = w[(w[:, 0] != w[:, 1]) & (w[:, 1] != w[:, 2]) & (w[:, 2] != w[:, 0])]
        m = Mesh(v[first].astype(np.float32), w.astype(np.uint32))
        for _ in range(2):
            try:
                return Manifold(m)
            except Exception:
                m.merge()
    return None


def make_mesh(job: tuple[str, str]) -> None:
    source, target = job
    out = Manifold()
    for s in import_step(source).solids():
        for tolerance, angle in MESHES:
            verts, tris = s.tessellate(tolerance, angle)
            q = weld(np.array([(p.X, p.Y, p.Z) for p in verts]), np.array(tris))
            if q is not None and abs(q.volume() / s.volume - 1) < 0.02:
                break
        else:
            raise RuntimeError(f"{source}: no watertight mesh")
        out = q if out.is_empty() else out + q
    m = out.to_mesh()
    np.savez(target, v=np.array(m.vert_properties)[:, :3], t=np.array(m.tri_verts))


def load(out: Path) -> None:
    _S["out"] = out
    _S["vehicle"] = v = json.loads((out / "vehicle/assembly_vehicle.json").read_text(encoding="utf-8"))
    _S["inst"] = {i["name"]: i for i in v["instances"]}
    _S["mesh"], _S["still"] = {}, {}


def mesh_path(mesh: str) -> Path:
    return _S["out"] / f"clearance/mesh/{mesh}.npz"


def mesh(name: str) -> Manifold:
    if name not in _S["mesh"]:
        z = np.load(mesh_path(name))
        _S["mesh"][name] = Manifold(Mesh(z["v"].astype(np.float32), z["t"].astype(np.uint32)))
    return _S["mesh"][name]


def put(instance: str, m: np.ndarray) -> Manifold:
    return mesh(_S["inst"][instance]["mesh"]).transform(np.asarray(m)[:3])


def rest(instance: str) -> np.ndarray:
    return np.array(_S["inst"][instance]["matrix"])


def under(node: str) -> list[str]:
    nodes = _S["vehicle"]["nodes"]

    def inside(n):
        while n is not None:
            if n == node:
                return True
            n = nodes[n]["parent"]
        return False
    return [k for k, i in _S["inst"].items() if inside(i["node"])]


def still(names: tuple[str, ...]) -> tuple[list[Manifold], np.ndarray]:
    """Parts that stay in place, with their boxes."""
    if names not in _S["still"]:
        parts = [put(n, rest(n)) for n in names]
        _S["still"][names] = parts, np.array([p.bounding_box() for p in parts])
    return _S["still"][names]


def met(body: Manifold, names: tuple[str, ...], but: tuple[str, ...] = ()) -> list[tuple[str, float, list]]:
    if not names:
        return []
    parts, boxes = still(names)
    b = np.array(body.bounding_box())
    out = []
    for k in np.nonzero(((b[:3] <= boxes[:, 3:]) & (boxes[:, :3] <= b[3:])).all(1))[0]:
        if names[k] not in but:
            c = body ^ parts[k]
            if not c.is_empty() and c.volume() > TOUCH:
                out.append((names[k], c.volume(), [round(float(x)) for x in c.bounding_box()]))
    return out


# --------------------------------------------------------------------- gun --

def gun_pose(n: str, traverse: float, elevation: float) -> np.ndarray:
    nodes = _S["vehicle"]["nodes"]
    t, e = np.array(nodes["Turret"]["matrix"]), np.array(nodes["Gun_elevating"]["matrix"])
    return br.turn(t[:3, 3], t[:3, 2], traverse) @ br.turn(e[:3, 3], e[:3, 2], elevation) @ rest(n)


def gun_hits(traverse: float, elevation: float, names, but=()) -> dict[str, float]:
    out: dict[str, float] = defaultdict(float)
    for n in EXTERNAL:
        for other, volume, box in met(put(n, gun_pose(n, traverse, elevation)), names, but):
            if box[5] - box[2] > GRAZE:
                out[other] += volume
    return dict(out)


def gun_job(job) -> dict:
    traverse, names = job
    low, top = tu.EL.min, tu.EL.max
    out = {"traverse": traverse, "antenna": {}}
    for e in (low, 0.0, top):
        hits = gun_hits(traverse, e, names)
        if any(a in hits for a in ANTENNA):
            out["antenna"][f"{e:g}"] = True
        out[f"at_{e:g}"] = {k: round(v) for k, v in hits.items() if k not in ANTENNA}
    first = {}
    if out[f"at_{low:g}"]:
        free, hit = 0.0 if not out["at_0"] else top, low
        while free - hit > 0.06:
            mid = (free + hit) / 2
            hits = gun_hits(traverse, mid, names, ANTENNA)
            if hits:
                hit, first = mid, hits
            else:
                free = mid
        low = free
    return out | {"lowest": round(low, 2), "first": sorted(first)}


# ------------------------------------------------------------------- track --

def side_shift(m: np.ndarray, side: str) -> np.ndarray:
    if side == "R":
        m = lo.world_mirror() @ m @ lo.local_mirror("track_link")
    shift = np.eye(4)
    shift[1, 3] = -lo.vehicle_centre_y()
    return shift @ m


def read_shapes(files: list[str]) -> tuple[list, dict, dict]:
    """Different link poses (4 mm along, 1 mm up, a degree), the range of every arm, and the angles
    (in steps of 2 degrees) that neighbouring arms have at the same time."""
    poses, arms, pairs = {}, defaultdict(lambda: [0.0, 0.0]), defaultdict(set)
    for f in files:
        rows = np.loadtxt(f)
        for sd, side in enumerate("LR"):
            r = rows[rows[:, 1] == sd]
            turned = np.degrees(r[:, 2:10])
            for k in range(8):
                for j in range(k + 1, min(k + 3, 8)):
                    for a, b in np.unique(np.round(turned[:, [k, j]] / 2).astype(int) * 2, axis=0):
                        pairs[side, k + 1, float(a)].add((j + 1, float(b)))
                a = turned[:, k]
                q = arms[f"{side}{k + 1}"]
                q[0], q[1] = min(q[0], a.min()), max(q[1], a.max())
            pins = r[:, 10:].reshape(len(r), -1, 2) * 1000
            a, b = pins[:, :-1].reshape(-1, 2), pins[:, 1:].reshape(-1, 2)
            angle = np.degrees(np.arctan2(b[:, 1] - a[:, 1], b[:, 0] - a[:, 0]))
            key = np.column_stack([np.round(a[:, 0] / 4), np.round(a[:, 1]), np.round(angle)]).astype(int)
            _, first = np.unique(key, axis=0, return_index=True)
            for i in first:
                poses.setdefault((side, *key[i]), (a[i], b[i], f, float(np.repeat(r[:, 0], pins.shape[1] - 1)[i])))
    return [(k[0], *v) for k, v in poses.items()], {k: [round(x, 1) for x in v] for k, v in arms.items()}, pairs


def link_job(job) -> list:
    poses, names = job
    out = []
    v = np.array(np.load(mesh_path("gear_track_link"))["v"])
    corners = np.array(np.meshgrid(*zip(v.min(0), v.max(0)))).reshape(3, -1)
    _, boxes = still(names)
    for side, a, b, f, t in poses:
        m = side_shift(lo.link_matrix(a, b), side)
        p = m[:3, :3] @ corners + m[:3, 3:]
        if ((p.min(1) <= boxes[:, 3:]) & (boxes[:, :3] <= p.max(1))).all(1).any():
            for n, volume, box in met(put(f"gear_link_{side}01", m), names):
                out.append(("link_" + side, n, volume, box, f"{Path(f).stem} t {t:.2f} s"))
    return out


def arm_job(job) -> list:
    """One arm with its wheels at an angle, against the hull and against its neighbours at the angles they had then."""
    side, k, angle, names, others = job
    out = []
    parts = station(side, k)
    for n in parts:
        body = put(n, station_pose(side, k, angle) @ rest(n))
        for other, volume, box in met(body, names):
            out.append((n, other, volume, box, f"arm {angle:g} deg"))
        for j, a in others:
            for o in station(side, j):
                q = put(o, station_pose(side, j, a) @ rest(o))
                c = body ^ q
                if not c.is_empty() and c.volume() > TOUCH:
                    out.append((n, o, c.volume(), [round(float(x)) for x in c.bounding_box()], f"arms {angle:g} and {a:g} deg"))
    return out


def station(side: str, k: int) -> list[str]:
    s = f"{side}{k}"
    return [n for n in _S["inst"] if n == f"gear_arm_{s}" or n.startswith((f"gear_wheel_{s}_", f"gear_tyre_{s}_"))]


def station_pose(side: str, k: int, angle: float) -> np.ndarray:
    x, z = lo.arm_pivot(k - 1, side)
    return br.turn((x, 0, z), (0, 1, 0), angle)


def lift(side: str, k: int, rise: float) -> float:
    """Arm angle (deg against the CAD, + about Y) that lifts the wheel by this much."""
    s = lo.rg.SU
    lead = 1.0 if lo.arm_pivot(k - 1, side)[0] < lo.station_x(k - 1) else -1.0
    now = np.arcsin(np.sin(np.radians(s.arm_static_angle)) - rise / s.arm_length)
    return float(lead * (np.degrees(now) - s.arm_static_angle))


# ------------------------------------------------------------------ output --

def worst(rows: list) -> list[dict]:
    best: dict = {}
    count: dict = defaultdict(int)
    for a, b, volume, box, when in rows:
        count[a, b] += 1
        if volume > best.get((a, b), (0,))[0]:
            best[a, b] = volume, box, when
    return [{"part": a, "meets": b, "volume_mm3": round(v), "box": box, "when": when, "poses": count[a, b]}
            for (a, b), (v, box, when) in sorted(best.items(), key=lambda x: -x[1][0])]


def spans(angles: list[float], step: float) -> str:
    out, start = [], None
    for i, a in enumerate(angles):
        start = a if start is None else start
        if i + 1 == len(angles) or angles[i + 1] - a > step * 1.5:
            out.append(f"{start:g}" if start == a else f"{start:g}-{a:g}")
            start = None
    return ", ".join(out)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("out", nargs="?", default="out")
    ap.add_argument("--gun", action="store_true", help="only the gun")
    ap.add_argument("--step", type=float, default=1.0, help="of the traverse, deg")
    ap.add_argument("--track", nargs="*", help="only the track, with these files of drive_check")
    ap.add_argument("--drop", type=float, default=-250.0, help="how far the road wheels hang down, mm; up they go to max_travel of drive.yaml")
    args = ap.parse_args()
    out = Path(args.out).resolve()
    load(out)
    start = time.time()
    (out / "clearance/mesh").mkdir(parents=True, exist_ok=True)
    hull, gear = under("Hull"), under("RunningGear_L") + under("RunningGear_R")
    turret = under("Turret_carried")
    jobs = []
    for m in {_S["inst"][n]["mesh"] for n in hull + gear + turret + list(EXTERNAL)}:
        source = out / _S["vehicle"]["meshes"][m]["glb"].replace(".glb", ".step")
        if not mesh_path(m).exists() or mesh_path(m).stat().st_mtime < source.stat().st_mtime:
            jobs.append((str(source), str(mesh_path(m))))
    with ProcessPoolExecutor() as pool:
        list(pool.map(make_mesh, jobs))
    print(f"{len(jobs)} meshes, {time.time() - start:.0f} s")
    lines = ["# 動く部品の当たり", ""]
    with ProcessPoolExecutor(initializer=load, initargs=(out,)) as pool:
        if args.track is None:
            names = tuple(hull + gear)
            rows = list(pool.map(gun_job, [(float(t), names) for t in np.arange(0, 360, args.step)], chunksize=4))
            on_turret = {f"{e:g}": gun_hits(0.0, e, tuple(turret)) for e in np.arange(tu.EL.min, tu.EL.max + 0.1, 1.0)}
            (out / "clearance/gun.json").write_text(json.dumps({"rows": rows, "turret_fittings": on_turret}, indent=1), encoding="utf-8")
            if args.step == 1:
                FLOOR.write_text(json.dumps({
                    "about": "check_clearance.py が書く。旋回角 0-359 度(+ = 左)ごとに、砲身と防盾が車体と外装品に当たらない最低の仰角(度)。曲がるアンテナは除く",
                    "elevation_deg": [r["lowest"] for r in rows]}, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
            lines += ["## 主砲", "", f"- 0°で当たる(アンテナを除く): {spans([r['traverse'] for r in rows if r['at_0']], args.step) or 'なし'}",
                      f"- アンテナに触れる旋回角(仰角 0°): {spans([r['traverse'] for r in rows if '0' in r['antenna']], args.step)}",
                      f"- 砲塔に付いた外装品との当たり: {sorted({k for v in on_turret.values() for k in v}) or 'なし'}", "",
                      "| 旋回角 | 下げられる限度 | 先に当たる物 |", "|---|---|---|"]
            lines += [f"| {r['traverse']:g}° | {r['lowest']:.1f}° | {', '.join(r['first'])} |" for r in rows if r["first"]]
        if not args.gun:
            names = tuple(hull)
            poses, arms, pairs = read_shapes(args.track or [])
            rows = [x for r in pool.map(link_job, [(poses[i::200], names) for i in range(200)]) for x in r]
            limit = yaml.safe_load((FLOOR.parent / "drive.yaml").read_text(encoding="utf-8"))["suspension"]["max_travel"]["value"]
            jobs = []
            for side in "LR":
                for k in range(1, 9):
                    jobs += [(side, k, round(lift(side, k, rise), 2), names, []) for rise in np.linspace(args.drop, limit[k - 1], 12)]
            jobs += [(side, k, a, (), sorted(near)) for (side, k, a), near in pairs.items()]
            wheels = [x for r in pool.map(arm_job, jobs) for x in r]
            result = {"arms": arms, "link_poses": len(poses), "links": worst(rows), "wheels": worst(wheels)}
            (out / "clearance/track.json").write_text(json.dumps(result, indent=1), encoding="utf-8")
            lines += ["", "## 履帯と転輪", "", f"調べた履板の姿勢 {len(poses)} 通り。転輪は {args.drop:g} mm から上がりの限度 {limit} mm まで。", "",
                      "| 部品 | 相手 | 重なり(mm³) | 場所 | そのとき |", "|---|---|---|---|---|"]
            lines += [f"| {r['part']} | {r['meets']} | {r['volume_mm3']} | {r['box']} | {r['when']} |" for r in result["links"] + result["wheels"]]
    (out / "clearance/report.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(f"done, {time.time() - start:.0f} s")


if __name__ == "__main__":
    main()
