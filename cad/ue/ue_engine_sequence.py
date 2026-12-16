"""Make a Level Sequence that turns the HL 230 crank mechanism in UE.

Run inside the Unreal Editor (Python) with the level
/Game/TankSim/Maps/EngineTest open. Input: cad/out/engine/anim_engine.json
(written by build_engine_anim.py).

What it does
  * finds the 37 StaticMeshActors of the engine by their labels
    (crankshaft, rod_NN, piston_NN, piston_pin_NN)
  * works out the CAD -> UE basis from the actors at crank angle 0
    (mm -> cm, and whether Y is mirrored by the glTF import)
  * keys every actor's world transform for one four-stroke cycle
    (0 .. 720 deg, one key per sample) in /Game/TankSim/Engine/Seq_CrankCycle
  * places a looping LevelSequenceActor in the level

Timing: display rate 90 fps and one key per 2 deg, so play rate 1.0 is
30 rpm of the crankshaft. Play rate = rpm / 30 (idle 800 rpm = 26.7).

Motion per actor: W(theta) = C D(theta) C^-1 W(0), with
D(theta) = M(theta) M(0)^-1 from the CAD matrices and C the basis change.
This keeps whatever constant axis fix the import put into the meshes.
"""
from __future__ import annotations

import json
import math

import unreal

ANIM = r"D:\TankSim\cad\out\engine\anim_engine.json"
SEQ_DIR = "/Game/TankSim/Engine"
SEQ_NAME = "Seq_CrankCycle"
DISPLAY_FPS = 90
BASE_RPM = 30.0
MM_TO_CM = 0.1


# ------------------------------------------------------------ small math ----

def mat3(m16):
    """Rotation part, re-orthonormalised: the JSON rounds matrix entries to 4
    decimals (cos 30 deg = 0.866), which otherwise shows up as ~0.5 deg in
    angle_between() and slightly skews the keyed rotations."""
    x = [m16[0], m16[4], m16[8]]
    z = [m16[2], m16[6], m16[10]]
    nx = math.sqrt(sum(v * v for v in x))
    x = [v / nx for v in x]
    d = sum(z[i] * x[i] for i in range(3))
    z = [z[i] - d * x[i] for i in range(3)]
    nz = math.sqrt(sum(v * v for v in z))
    z = [v / nz for v in z]
    y = [z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0]]
    return [[x[0], y[0], z[0]], [x[1], y[1], z[1]], [x[2], y[2], z[2]]]


def vec3(m16):
    return [m16[3], m16[7], m16[11]]


def mm(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def mv(a, v):
    return [sum(a[i][k] * v[k] for k in range(3)) for i in range(3)]


def tr(a):
    return [[a[j][i] for j in range(3)] for i in range(3)]


def sub(a, b):
    return [a[i] - b[i] for i in range(3)]


def add(a, b):
    return [a[i] + b[i] for i in range(3)]


def scale(v, s):
    return [x * s for x in v]


def flip(a, s):
    """F a F with F = diag(1, s, 1)."""
    f = [1.0, s, 1.0]
    return [[a[i][j] * f[i] * f[j] for j in range(3)] for i in range(3)]


def angle_between(r1, r2):
    """Rotation angle (deg) of r1^T r2."""
    d = mm(tr(r1), r2)
    c = max(-1.0, min(1.0, (d[0][0] + d[1][1] + d[2][2] - 1.0) / 2.0))
    return math.degrees(math.acos(c))


# ---------------------------------------------------------- UE helpers -----

def uvec(v):
    return unreal.Vector(v[0], v[1], v[2])


def lvec(u):
    return [u.x, u.y, u.z]


def actor_rt(actor):
    """World rotation as a column matrix (columns = rotated X, Y, Z) and location."""
    t = actor.get_actor_transform()
    rot = t.rotation.rotator()
    x = lvec(rot.get_forward_vector())
    y = lvec(rot.get_right_vector())
    z = lvec(rot.get_up_vector())
    r = [[x[i], y[i], z[i]] for i in range(3)]
    return r, lvec(t.translation)


def rotator_from(r):
    x = uvec([r[0][0], r[1][0], r[2][0]])
    z = uvec([r[0][2], r[1][2], r[2][2]])
    rot = unreal.MathLibrary.make_rot_from_xz(x, z)
    return [rot.roll, rot.pitch, rot.yaw]


def unwrap(prev, cur):
    """Pick the Euler triple equivalent to cur that is closest to prev."""
    r, p, y = cur
    cands = [(r, p, y), (r + 180.0, 180.0 - p, y + 180.0)]
    best = None
    for c in cands:
        if prev is None:
            out = list(c)
        else:
            out = [c[i] + 360.0 * round((prev[i] - c[i]) / 360.0) for i in range(3)]
        d = 0.0 if prev is None else sum(abs(out[i] - prev[i]) for i in range(3))
        if best is None or d < best[0]:
            best = (d, out)
    return best[1]


def find_actors(names):
    actors = unreal.get_editor_subsystem(unreal.EditorActorSubsystem).get_all_level_actors()
    by_label = {}
    for a in actors:
        if isinstance(a, unreal.StaticMeshActor):
            by_label.setdefault(a.get_actor_label(), []).append(a)
    found, missing = {}, []
    for n in names:
        hit = by_label.get(n)
        if not hit:
            # tolerate import suffixes such as "rod_07_1" or "rod_07.001"
            hit = [a for lab, lst in by_label.items() for a in lst
                   if lab.startswith(n) and not lab[len(n):len(n) + 1].isalnum()
                   and not lab[len(n):].startswith("_pin")]
        if len(hit) == 1:
            found[n] = hit[0]
        else:
            missing.append((n, len(hit or [])))
    return found, missing


def channel_map(section):
    """Channels by name. UE 5.9 names them "Location.X_1" etc. (object-name
    suffix), so a trailing "_<number>" is stripped."""
    chans = {}
    for c in section.get_all_channels():
        name = str(c.get_name())
        head, sep, tail = name.rpartition("_")
        if sep and tail.isdigit() and "." in head:
            name = head
        chans[name] = c
    return chans


# ---------------------------------------------------------------- main -----

def main():
    with open(ANIM, encoding="utf-8") as f:
        data = json.load(f)
    inst = data["instances"]
    angles = data["angles_deg"]
    step = data["step_deg"]
    names = list(inst.keys())

    actors, missing = find_actors(names)
    if missing:
        raise RuntimeError(f"actors not found or ambiguous: {missing}")
    for n, a in actors.items():
        parent = a.get_attach_parent_actor()
        if parent is not None:
            pr, pt = actor_rt(parent)
            if math.dist(pt, [0.0, 0.0, 0.0]) > 1e-3 or angle_between(pr, [[1, 0, 0], [0, 1, 0], [0, 0, 1]]) > 1e-3:
                raise RuntimeError(f"{n} is attached to a moved parent ({parent.get_actor_label()}); "
                                   "detach it keeping the world transform, then run again")

    # basis: is Y mirrored? compare actor locations with CAD translations at 0
    w0 = {n: actor_rt(a) for n, a in actors.items()}
    err = {}
    for s in (1.0, -1.0):
        e = 0.0
        for n in names:
            t0 = vec3(inst[n][0])
            p = [t0[0] * MM_TO_CM, t0[1] * MM_TO_CM * s, t0[2] * MM_TO_CM]
            e = max(e, math.dist(p, w0[n][1]))
        err[s] = e
    s = min(err, key=err.get)
    unreal.log(f"[engine] basis Y sign {s:+.0f}, location error at 0 deg {err[s]:.3f} cm "
               f"(other sign {err[-s]:.1f} cm)")
    if err[s] > 0.5:
        raise RuntimeError(f"actor locations do not match the CAD frame (best {err[s]:.2f} cm)")

    # constant mesh axis fix per part must agree between instances of a part
    fixes = {}
    for n in names:
        r_cad = flip(mat3(inst[n][0]), s)
        b = mm(tr(r_cad), w0[n][0])
        mesh = actors[n].static_mesh_component.static_mesh
        fixes.setdefault(mesh.get_name() if mesh else n, []).append(b)
    spread = max(angle_between(v[0], b) for v in fixes.values() for b in v)
    unreal.log(f"[engine] mesh axis fix spread between instances {spread:.3f} deg")

    # sequence asset
    path = f"{SEQ_DIR}/{SEQ_NAME}"
    if unreal.EditorAssetLibrary.does_asset_exist(path):
        unreal.EditorAssetLibrary.delete_asset(path)
    seq = unreal.AssetToolsHelpers.get_asset_tools().create_asset(
        SEQ_NAME, SEQ_DIR, unreal.LevelSequence, unreal.LevelSequenceFactoryNew())
    # tick resolution must be a multiple of the display rate, otherwise keys
    # on display frames get rounded to the nearest tick (24000/90 is not whole)
    seq.set_tick_resolution(unreal.FrameRate(DISPLAY_FPS * 200, 1))
    seq.set_display_rate(unreal.FrameRate(DISPLAY_FPS, 1))
    frames_per_deg = DISPLAY_FPS / (6.0 * BASE_RPM)          # 0.5 frame per deg at 30 rpm
    frame_of = [int(round(a * frames_per_deg)) for a in angles]
    if any(abs(a * frames_per_deg - f) > 1e-6 for a, f in zip(angles, frame_of)):
        raise RuntimeError("step does not fall on whole frames; use step 2 deg")
    seq.set_playback_start(0)
    seq.set_playback_end(frame_of[-1])

    targets = {}
    for n in names:
        actor = actors[n]
        r_w0, t_w0 = w0[n]
        r0 = mat3(inst[n][0])
        t0 = vec3(inst[n][0])
        binding = seq.add_possessable(actor)
        track = binding.add_track(unreal.MovieScene3DTransformTrack)
        sec = track.add_section()
        sec.set_range(0, frame_of[-1] + 1)
        try:
            sec.set_editor_property("use_quaternion_interpolation", True)
        except Exception:
            pass
        ch = channel_map(sec)
        prev = None
        targets[n] = []
        for k, m16 in enumerate(inst[n]):
            rk, tk = mat3(m16), vec3(m16)
            d_r = mm(rk, tr(r0))
            d_t = sub(tk, mv(d_r, t0))
            d_r_ue = flip(d_r, s)
            d_t_ue = scale([d_t[0], d_t[1] * s, d_t[2]], MM_TO_CM)
            r_w = mm(d_r_ue, r_w0)
            t_w = add(mv(d_r_ue, t_w0), d_t_ue)
            rpy = unwrap(prev, rotator_from(r_w))
            prev = rpy
            targets[n].append((r_w, t_w))
            fn = unreal.FrameNumber(frame_of[k])
            vals = {"Location.X": t_w[0], "Location.Y": t_w[1], "Location.Z": t_w[2],
                    "Rotation.X": rpy[0], "Rotation.Y": rpy[1], "Rotation.Z": rpy[2]}
            for cname, v in vals.items():
                ch[cname].add_key(fn, v, 0.0, unreal.MovieSceneTimeUnit.DISPLAY_RATE,
                                  unreal.MovieSceneKeyInterpolation.LINEAR)
        for cname in ("Scale.X", "Scale.Y", "Scale.Z"):
            if cname in ch:
                ch[cname].set_default(1.0)
    unreal.EditorAssetLibrary.save_asset(path)

    # looping player in the level
    sub_sys = unreal.get_editor_subsystem(unreal.EditorActorSubsystem)
    for a in sub_sys.get_all_level_actors():
        if isinstance(a, unreal.LevelSequenceActor) and a.get_actor_label() == "CrankCycle":
            sub_sys.destroy_actor(a)
    lsa = sub_sys.spawn_actor_from_class(unreal.LevelSequenceActor, unreal.Vector(0, 0, 0))
    lsa.set_actor_label("CrankCycle")
    lsa.set_sequence(seq)
    ps = lsa.get_editor_property("playback_settings")
    loop = unreal.MovieSceneSequenceLoopCount()
    loop.set_editor_property("value", -1)
    ps.set_editor_property("loop_count", loop)
    ps.set_editor_property("play_rate", 1.0)
    try:
        ps.set_editor_property("auto_play", True)
    except Exception:
        lsa.set_editor_property("auto_play", True)
    lsa.set_editor_property("playback_settings", ps)

    unreal.log(f"[engine] {len(names)} actors x {len(angles)} keys, step {step} deg, "
               f"{frame_of[-1]} frames at {DISPLAY_FPS} fps = {BASE_RPM:.0f} rpm at play rate 1")
    return seq, actors, targets, frame_of


def verify(seq, actors, targets, frame_of, samples=(0, 45, 90, 180, 270, 360)):
    """Scrub the sequence in Sequencer and compare actors with the targets."""
    lib = unreal.LevelSequenceEditorBlueprintLibrary
    lib.open_level_sequence(seq)
    worst_t, worst_r = 0.0, 0.0
    for k in samples:
        lib.set_current_time(frame_of[k])
        for n, a in actors.items():
            r, t = actor_rt(a)
            rt, tt = targets[n][k]
            worst_t = max(worst_t, math.dist(t, tt))
            worst_r = max(worst_r, angle_between(r, rt))
    lib.close_level_sequence()
    unreal.log(f"[engine] verify: max location error {worst_t:.4f} cm, max rotation error {worst_r:.4f} deg")
    return worst_t, worst_r


if __name__ == "__main__":
    _seq, _actors, _targets, _frames = main()
    verify(_seq, _actors, _targets, _frames)
