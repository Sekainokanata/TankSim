"""Checks of the crew's views and of the sight (Source/TankSim/Crew), while playing. Run in the Python of the editor:

    import sys; sys.path.insert(0, r"D:\\TankSim\\cad\\ue")
    import ue_crew as c
    c.tour()      # goes through the views and takes a picture of each, with the sight's plates (UE/TankSim/Saved/Screenshots)
    c.check()     # lays the middle spike on the ground, sets the range to there, fires: does the shell hit where the spike was? c.RESULT

Tunisia is the better place for check(): there is ground at all distances.
"""
from __future__ import annotations

import math

import unreal

import ue_shots

VIEWS = ("outside", "sight", "gunner", "commander", "hatch", "loader", "driver")
RESULT: dict = {}


def _tiger():
    world = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem).get_game_world()
    if not world:
        raise RuntimeError("not playing")
    return world, unreal.GameplayStatics.get_actor_of_class(world, unreal.TigerMechanism)


def _run(tick) -> None:
    """Calls tick(dt) each frame until it says True."""
    def step(dt: float) -> None:
        try:
            if not tick(dt):
                return
        except Exception as error:                       # the game has ended
            RESULT.update(done=True, error=str(error))
        unreal.unregister_slate_post_tick_callback(handle)
        unreal.log(f"[crew] {RESULT}")

    handle = unreal.register_slate_post_tick_callback(step)


def _ground(world, tiger, eye, way):
    """How far the ground is that way (m), or None."""
    hit = unreal.SystemLibrary.line_trace_single_for_objects(world, eye, eye + way * 600000.0, [unreal.ObjectTypeQuery.OBJECT_TYPE_QUERY1], True, [tiger],
                                                             unreal.DrawDebugTrace.NONE, True)
    return (hit.to_tuple()[5] - eye).length() / 100.0 if hit else None


def _spike(world, tiger) -> dict:
    """The line over the middle spike, and where it meets the ground."""
    s = list(tiger.get_crew_state())
    eye, way = unreal.Vector(*s[4:7]), unreal.Vector(*s[7:10])
    right = unreal.Vector(0, 0, 1).cross(way).normal()
    return {"mg": s[1] > 0.5, "range": s[2], "drop": s[3], "eye": eye, "way": way, "right": right, "up": way.cross(right),
            "distance": _ground(world, tiger, eye, way)}


def tour(wait: float = 4.0) -> None:
    world, tiger = _tiger()
    RESULT.clear()
    RESULT.update(done=False, views=[], fps={})
    state = {"t": 0.0, "k": 0, "frames": 0, "asked": False}
    tiger.set_crew_view(1)

    def tick(dt: float) -> bool:
        state["t"] += dt
        state["frames"] += 1
        name = VIEWS[state["k"] + 1]
        if state["t"] >= wait and not state["asked"]:
            RESULT["fps"][name] = round(state["frames"] / state["t"], 1)
            RESULT["views"].append({"view": name, "state": [round(v, 3) for v in tiger.get_crew_state()]})
            unreal.SystemLibrary.execute_console_command(world, "Shot showui")
            state["asked"] = True
        if state["t"] < wait + 1.0:
            return False
        state.update(t=0.0, frames=0, asked=False, k=state["k"] + 1)
        last = state["k"] + 1 >= len(VIEWS)
        tiger.set_crew_view(0 if last else state["k"] + 1)
        RESULT["done"] = last
        return last

    _run(tick)


def check(distances: tuple = (300, 800, 1500, 2500), mg: tuple = (400,)) -> None:
    """The gunner's work for ground about as far as this (m): range, spike on it, fire. One shot of the gun each, then short bursts of the machine gun.

    RESULT["shots"]: set and real distance (m), and how far above and to the right of the spike the shell passed, seen from the sight (m and mil).
    The bore is 0.44 m to the right of the sight and 0.07 m below it; the gun spreads by about 0.3 mil, and shells drift to the right.
    """
    world, tiger = _tiger()
    shots = tiger.get_editor_property("shots")
    side = ue_shots.AIM.get(unreal.GameplayStatics.get_current_level_name(world), (0.0, 0.0))[0]
    names = [str(n) for n in tiger.get_channel_names()]
    todo = [(d, False) for d in distances] + [(d, True) for d in mg]
    RESULT.clear()
    RESULT.update(done=False, shots=[])
    state = {"step": "turn", "t": 0.0, "elevation": 0.0}
    tiger.set_crew_view(1)

    def lay(now, hand, up) -> bool:
        off = {"hand": hand - now["hand"] - now["oil"], "elevation": up - now["elevation"]}
        there = all(abs(x) < 0.01 for x in off.values())
        for k, rate in (("hand", "hand_traverse_rate"), ("elevation", "elevation_rate")):
            tiger.set_editor_property(rate, 0.0 if there else max(-5.0, min(5.0, 4 * off[k])))
        return there or state["t"] > 20

    def tick(dt: float) -> bool:
        state["t"] += dt
        want, coax = todo[0]
        now = dict(zip(names, tiger.get_channels()))
        seen = dict(zip(ue_shots.NAMES, shots.get_shot_state()))
        if state["step"] == "turn":                                                      # to the side, the gun level; then look for ground
            tiger.set_sight(coax, want)
            if lay(now, -side, 0.0) and state["t"] > 2.5 and now["recoil"] < 0.1:
                s, found = _spike(world, tiger), []
                for k in range(-160, 101):
                    a = math.radians(k * 0.05)
                    d = _ground(world, tiger, s["eye"], s["way"] * math.cos(a) + s["up"] * math.sin(a))
                    if d and d < (1150 if coax else 3950):
                        found.append((abs(math.log(d / want)), k * 0.05))
                if not found:
                    raise RuntimeError("no ground that way")
                state.update(step="lay", t=0.0, elevation=now["elevation"] + min(found)[1])
        elif state["step"] == "lay":
            if lay(now, -side, state["elevation"]):
                state.update(step="range", t=0.0)
        elif state["step"] == "range":                                                   # the spike goes down with the range, so some rounds
            s = _spike(world, tiger)
            if s["distance"] is None or s["distance"] > (1200 if coax else 4000):
                state.update(step="lay", t=0.0, elevation=state["elevation"] - 0.05)
                return False
            tiger.set_sight(coax, s["distance"])
            if state["t"] > 1.0 and (abs(s["range"] - s["distance"]) < 0.01 * s["distance"] or state["t"] > 6):
                state.update(step="fly", t=0.0, spike=s, impacts=int(seen["impacts"]))
                tiger.set_coax_trigger(True) if coax else tiger.fire()
        elif state["step"] == "fly":
            if coax and state["t"] > 0.3:
                tiger.set_coax_trigger(False)
            if int(seen["impacts"]) == state["impacts"] and state["t"] < 12:
                return False
            s = state["spike"]
            hit = unreal.Vector(100 * seen["x"], -100 * seen["y"], 100 * seen["z"]) - s["eye"]
            far = hit.dot(s["way"]) / 100
            miss = {k: hit.dot(s[k]) / 100 for k in ("up", "right")}
            RESULT["shots"].append({"gun": "mg" if coax else "8.8 cm", "wanted_m": want, "set_m": round(s["range"], 1), "ground_m": round(s["distance"], 1),
                                    "hit": int(seen["impacts"]) > state["impacts"], "hit_m": round(far, 1), "spike_down_mil": round(s["drop"], 2),
                                    **{f"{k}_m": round(v, 2) for k, v in miss.items()}, **{f"{k}_mil": round(v / far * 1018.6, 2) for k, v in miss.items()}})
            state.update(step="load", t=0.0)
        elif state["t"] > (1.0 if coax else 5.5):
            tiger.set_coax_trigger(False)
            todo.pop(0)
            state.update(step="turn", t=0.0)
            if not todo:
                tiger.set_crew_view(0)
                RESULT["done"] = True
                return True
        return False

    _run(tick)
