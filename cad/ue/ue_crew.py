"""Checks of the crew's views and of the sight (Source/TankSim/Crew), while playing. Run in the Python of the editor:

    import sys; sys.path.insert(0, r"D:\\TankSim\\cad\\ue")
    import ue_crew as c
    c.tour()      # goes through the views and takes a picture of each, with the sight's plates (UE/TankSim/Saved/Screenshots)
    c.hull()      # the same for the machine gun in the hull and its sight KZF 2: bursts at ground about 200 m away; c.RESULT
    c.check()     # lays the middle spike on the ground, sets the range to there, fires: does the shell hit where the spike was? c.RESULT

Tunisia is the better place for check(): there is ground at all distances.
"""
from __future__ import annotations

import math
from pathlib import Path

import unreal

import ue_shots

VIEWS = ("outside", "sight", "gunner", "commander", "hatch", "loader", "driver", "hull_sight", "radio", "periscope")
# what tour() goes through: name of the picture, number of the view, and where to look if not straight on (deg to the right, up)
TOUR = [(name, k, None) for k, name in enumerate(VIEWS) if k] + [("driver_wheel", 6, (0, -40)), ("driver_panel", 6, (75, -20)), ("driver_panel_right", 6, (118, -25)),
                                                                ("driver_left", 6, (-70, -20)), ("commander_side", 3, (72, 0)), ("gunner_port", 2, (-80, -5)),
                                                                ("radio_set", 8, (-60, -8)), ("radio_gun", 8, (0, -25)), ("radio_right", 8, (70, -10))]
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

    def go() -> None:
        _, view, look = TOUR[state["k"]]
        tiger.set_crew_view(view)
        if look:
            tiger.set_crew_look(*look)

    go()

    def tick(dt: float) -> bool:
        state["t"] += dt
        state["frames"] += 1
        name = TOUR[state["k"]][0]
        if state["t"] >= wait and not state["asked"]:
            RESULT["fps"][name] = round(state["frames"] / state["t"], 1)
            RESULT["views"].append({"view": name, "state": [round(v, 3) for v in tiger.get_crew_state()]})
            unreal.SystemLibrary.execute_console_command(world, "Shot showui")
            state["asked"] = True
        if state["t"] < wait + 1.0:
            return False
        state.update(t=0.0, frames=0, asked=False, k=state["k"] + 1)
        if state["k"] < len(TOUR):
            go()
            return False
        tiger.set_crew_view(0)
        RESULT["done"] = True
        return True

    _run(tick)


# m: how far above the spike of the KZF 2 the bullet passes there, mil (sim/sight_check, "ball")
KZF = ((100, 1.01), (150, 0.52), (200, 0.0), (250, -0.55), (300, -1.12), (400, -2.37), (500, -3.77), (600, -5.34), (800, -9.13))


def _kzf(distance: float) -> float:
    for (a, u), (b, v) in zip(KZF, KZF[1:]):
        if distance <= b or b == KZF[-1][0]:
            return u + (v - u) * (distance - a) / (b - a)
    return 0.0


def _aside(world, tiger, s, distance: float) -> float:
    """Where the bullet of the hull gun should pass beside the spike there, + = right, mil: lens beside the bore, tilt of the vehicle, wind (sim, 1.6 m above ground)."""
    text = (Path(unreal.Paths.convert_relative_path_to_full(unreal.Paths.project_content_dir())) / "TankSim/Shots/shots.txt").read_text(encoding="utf-8")
    east, north = (float(v) for v in next(line for line in text.splitlines() if line.startswith("air.wind")).split()[1:3])
    across = east * s["right"].x - north * s["right"].y                                    # m/s at 10 m, towards the right; y of the level = south
    lean = tiger.get_component_by_class(unreal.CameraComponent).get_up_vector().dot(s["right"])
    return 0.357 * (200 / distance - 1) + 1.935 * lean + 0.0673 * across * distance / 200


def hull(bursts: int = 12, want: float = 200.0) -> None:
    """The radio operator's work: looks for ground about that far within the swing of his gun, lays the spike on it and fires short bursts.

    RESULT["bursts"]: for each one where a bullet struck, seen from the spike (mil), and what is expected at that distance; RESULT["mean_mil"]:
    the mean of the differences, with its standard error. Single bullets scatter by 0.7 mil to the side and 0.9 up, only the mean says something about
    the sight. Bullets seen more than a tenth of the distance away from the spike have bounced before; they are listed, but not counted.
    """
    world, tiger = _tiger()
    shots = tiger.get_editor_property("shots")
    RESULT.clear()
    RESULT.update(done=False, bursts=[])
    tiger.set_crew_view(7)
    state = {"step": "look", "t": 0.0, "try": 0}
    ways = sorted(((y, p * 0.25) for y in range(-14, 15, 2) for p in range(-26, 41)), key=lambda w: abs(w[0]))

    def end(why: str = "") -> bool:
        tiger.set_hull_gun_trigger(False)
        good = [b for b in RESULT["bursts"] if not b["bounced"]]
        RESULT["counted"] = n = len(good)
        if n > 1:
            for k in ("up_less_expected", "right", "right_less_expected"):
                mean = sum(b[k] for b in good) / n
                RESULT.setdefault("mean_mil", {})[k] = [round(mean, 2), round(math.sqrt(sum((b[k] - mean) ** 2 for b in good) / (n - 1) / n), 2)]
        if why:
            RESULT["error"] = why
        tiger.set_crew_view(0)
        RESULT["done"] = True
        return True

    def tick(dt: float) -> bool:
        state["t"] += dt
        if state["step"] == "look" and state["t"] > 1.5:
            tiger.set_editor_property("hull_gun_yaw", 0.0)
            tiger.set_editor_property("hull_gun_pitch", 0.0)
            state.update(step="find", t=0.0)
        elif state["step"] == "find" and state["t"] > 0.5:
            s = _spike(world, tiger)
            found = []
            for yaw, pitch in ways:                                                       # + = left, up
                y, p = math.radians(yaw), math.radians(pitch)
                way = (s["way"] * math.cos(y) - s["right"] * math.sin(y)) * math.cos(p) + s["up"] * math.sin(p)
                d = _ground(world, tiger, s["eye"], way)
                if d and 120 < d < 700:
                    found.append((abs(math.log(d / want)), yaw, pitch))
            if not found:
                return end("no ground between 120 and 700 m in front of the gun")
            _, yaw, pitch = min(found)
            tiger.set_editor_property("hull_gun_yaw", float(yaw))
            tiger.set_editor_property("hull_gun_pitch", float(pitch))
            RESULT.update(gun_left_deg=yaw, gun_up_deg=pitch)
            state.update(step="rest", t=0.0)
        elif state["step"] == "rest" and state["t"] > 1.5:
            if sum(not b["bounced"] for b in RESULT["bursts"]) >= bursts or state["try"] >= 3 * bursts:
                return end("" if RESULT["bursts"] else "no bullet was seen to strike")
            seen = dict(zip(ue_shots.NAMES, shots.get_shot_state()))
            s = _spike(world, tiger)
            up = tiger.get_component_by_class(unreal.CameraComponent).get_up_vector()
            RESULT.update(heading_deg=round(math.degrees(math.atan2(-s["way"].y, s["way"].x)), 1), leans_right_deg=round(math.degrees(math.asin(up.dot(s["right"]))), 1))
            state.update(step="fly", t=0.0, spike=s, impacts=int(seen["impacts"]))
            state["try"] += 1
            tiger.set_hull_gun_trigger(True)
        elif state["step"] == "fly":
            if state["t"] > 0.3:
                tiger.set_hull_gun_trigger(False)
            seen = dict(zip(ue_shots.NAMES, shots.get_shot_state()))
            s = state["spike"]
            if int(seen["impacts"]) == state["impacts"] or not s["distance"]:
                if state["t"] > 4:
                    state.update(step="rest", t=0.0)
                return False
            at = unreal.Vector(100 * seen["x"], -100 * seen["y"], 100 * seen["z"]) - s["eye"]
            far = at.dot(s["way"]) / 100
            up, right = (at.dot(s[k]) / 100 / far * 1018.6 for k in ("up", "right"))
            RESULT["bursts"].append({"spike_m": round(s["distance"], 1), "hit_m": round(far, 1), "up": round(up, 2), "expected_up": round(_kzf(far), 2),
                                     "up_less_expected": round(up - _kzf(far), 2), "right": round(right, 2),
                                     "right_less_expected": round(right - _aside(world, tiger, s, max(far, 50.0)), 2), "bounced": abs(far / s["distance"] - 1) > 0.1})
            state.update(step="rest", t=0.0)
        return False

    _run(tick)


# about where to look for ground: deg to the right of the bow, m, machine gun; from the start in Tunisia the land straight ahead lies behind the edge
# of a ridge. check() tries the directions of ASIDE around each.
PLACES = {"Tunisia": ((-45, 940, False), (-40, 1190, False), (-35, 1600, False), (65, 2460, False), (-45, 480, True)),
          "Tiger131": ((10, 700, False), (10, 400, True))}
ASIDE = (0, 4, -4, 8, -8, 12, -12, 18, -18, 25, -25)
NEAREST = 100.0                                         # m, of the ground to shoot at


def check(places: tuple | None = None) -> None:
    """The gunner's work for ground about there (PLACES): spike on it, range, the gun up by what the spike went down, fire: one shot of the gun, or a
    short burst of the machine gun. Where no even ground is about as far as that in any direction near by, nothing is fired and RESULT["shots"] says so.

    RESULT["shots"]: set and real distance (m), and how far above and to the right of the spike the shell passed, seen from the sight (m and mil).
    The bore of the gun is 0.44 m to the right of the sight, that of the machine gun 0.90 m, both 0.07 m below it; the gun spreads by about 0.3 mil,
    and shells drift to the right.
    """
    world, tiger = _tiger()
    shots = tiger.get_editor_property("shots")
    names = [str(n) for n in tiger.get_channel_names()]
    todo = list(places or PLACES.get(unreal.GameplayStatics.get_current_level_name(world), PLACES["Tiger131"]))
    RESULT.clear()
    RESULT.update(done=False, shots=[])
    state = {"step": "turn", "t": 0.0, "elevation": 0.0, "try": 0, "round": 0}
    tiger.set_crew_view(1)

    def lay(now, hand, up, close=0.01) -> bool:
        off = {"hand": hand - now["hand"] - now["oil"], "elevation": up - now["elevation"]}
        there = abs(off["hand"]) < 0.01 and abs(off["elevation"]) < close
        for k, rate in (("hand", "hand_traverse_rate"), ("elevation", "elevation_rate")):
            tiger.set_editor_property(rate, 0.0 if there else max(-5.0, min(5.0, 4 * off[k])))
        return there or state["t"] > 25

    def clear(s, coax, distance) -> bool:
        """Is nothing in front of the bore, before the ground?"""
        free = _ground(world, tiger, s["eye"] + s["right"] * (90.0 if coax else 44.0) - s["up"] * 7.0, s["way"])
        return free is None or free > 0.9 * distance

    def tick(dt: float) -> bool:
        state["t"] += dt
        middle, want, coax = todo[0]
        side = middle + ASIDE[state["try"]]

        def give_up(why: str) -> bool:
            """The next direction; after the last one the next place."""
            if state["try"] + 1 < len(ASIDE):
                state.update(step="turn", t=0.0, **{"try": state["try"] + 1})
            else:
                RESULT["shots"].append({"gun": "mg" if coax else "8.8 cm", "right_deg": middle, "wanted_m": want, "not_fired": why})
                state.update(step="load", t=0.0)
            return False
        now = dict(zip(names, tiger.get_channels()))
        seen = dict(zip(ue_shots.NAMES, shots.get_shot_state()))
        if state["step"] == "turn":                                                      # to the side, the gun level; then look for ground
            tiger.set_sight(coax, want)
            if lay(now, -side, 0.0) and state["t"] > 1.5 and now["recoil"] < 0.1:
                s = _spike(world, tiger)
                angles = [k * 0.05 for k in range(-160, 101)]
                far = [_ground(world, tiger, s["eye"], s["way"] * math.cos(math.radians(a)) + s["up"] * math.sin(math.radians(a))) for a in angles]
                # about as far, and no edge near by: the next angles see ground nearly as far
                found = [(abs(math.log(d / want)), a, d) for a, before, d, after in zip(angles[1:], far, far[1:], far[2:])
                         if before and d and after and after < 1.15 * d and before > d / 1.15 and 0.6 < d / want < 1.6 and NEAREST < d < (1150 if coax else 3950)]
                if not found:
                    return give_up("no even ground there")
                _, up, distance = min(found)
                tiger.set_sight(coax, distance)
                # the line that the spike shall stay on: elevation of the gun less the drop of the spike
                state.update(step="lay", t=0.0, round=0, line=now["elevation"] - s["drop"] * 0.05625 + up)
        elif state["step"] == "lay":                                                     # the spike goes down with the range, the gun up with it
            s = _spike(world, tiger)
            if lay(now, -side, state["line"] + s["drop"] * 0.05625, 0.003) and state["t"] > 1.5:
                d = s["distance"]
                if d is None or not NEAREST < d < (1200 if coax else 4000):
                    return give_up("the spike has left the ground")
                if abs(s["range"] - d) < 0.015 * d:
                    if not clear(s, coax, d):
                        return give_up("something is in front of the bore")
                    state.update(step="fly", t=0.0, spike=s, impacts=int(seen["impacts"]))
                    tiger.set_coax_trigger(True) if coax else tiger.fire()
                    return False
                if state["round"] >= 5:
                    return give_up("the distance does not settle")
                tiger.set_sight(coax, d)
                state.update(t=0.0, round=state["round"] + 1)
        elif state["step"] == "fly":
            if coax and state["t"] > 0.3:
                tiger.set_coax_trigger(False)
            if int(seen["impacts"]) == state["impacts"] and state["t"] < 12:
                return False
            s = state["spike"]
            hit = unreal.Vector(100 * seen["x"], -100 * seen["y"], 100 * seen["z"]) - s["eye"]
            far = hit.dot(s["way"]) / 100
            miss = {k: hit.dot(s[k]) / 100 for k in ("up", "right")}
            RESULT["shots"].append({"gun": "mg" if coax else "8.8 cm", "right_deg": side, "wanted_m": want, "set_m": round(s["range"], 1), "ground_m": round(s["distance"], 1),
                                    "hit": int(seen["impacts"]) > state["impacts"], "hit_m": round(far, 1), "spike_down_mil": round(s["drop"], 2),
                                    **{f"{k}_m": round(v, 2) for k, v in miss.items()}, **{f"{k}_mil": round(v / far * 1018.6, 2) for k, v in miss.items()}})
            state.update(step="load", t=0.0)
        elif state["t"] > (1.0 if coax else 5.5):
            tiger.set_coax_trigger(False)
            todo.pop(0)
            state.update(step="turn", t=0.0, **{"try": 0})
            if not todo:
                tiger.set_crew_view(0)
                RESULT["done"] = True
                return True
        return False

    _run(tick)
