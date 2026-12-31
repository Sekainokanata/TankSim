"""What a frame costs while playing, part by part, and what is saved by switching things off. Run in the Python of the editor:

    import sys; sys.path.insert(0, r"D:\\TankSim\\cad\\ue")
    import ue_fps as f
    f.run()       # while playing, the vehicle left alone: about a minute and a half; then f.RESULT and the table in Saved/Bench

Each switch is measured between two runs with everything on, and compared with their mean: the editor itself gets faster and slower by some
percent within minutes. The rows of CONTROL have nothing to do with the vehicle: if they grow by the same part as the rest between two
measurements, the computer or the editor was slower and not the game.

    python cad/ue/ue_fps.py <file.csv> ...      the same table for files of the CSV profiler (UE/TankSim/Saved/Profiling/CSV), without Unreal
"""
from __future__ import annotations

import csv
import json
import sys
import time
from pathlib import Path

GT = "Exclusive/GameThread/"
ROWS = ("FrameTime", "GameThreadTime", "GPUTime", *(GT + n for n in ("UI", "TickActors", "EndOfFrameUpdates", "DeferredTickTime", "Landscape")),
        "DrawCall/SlateUI", "RHI/DrawCalls")
CONTROL = tuple(GT + n for n in ("ViewportMisc", "DebugHUD", "Tickables", "WorldTickMisc", "EventWait/EndPhysics"))
RESULT: dict = {}


def means(file) -> dict:
    """Mean of each row over the frames of one file; without the first and the last tenth."""
    with open(file, encoding="utf-8", errors="replace", newline="") as f:
        rows = list(csv.reader(f))
    # the names stand in the first line, and once more at the end with those that came later
    names = max((r for r in rows if "FrameTime" in r), key=len)
    data = [r for r in rows if r and "FrameTime" not in r and not r[0].startswith("[")]
    data = data[len(data) // 10: len(data) - len(data) // 10]
    out = {"frames": len(data)}
    for key in ROWS + CONTROL:
        if key in names:
            k = names.index(key)
            values = [float(r[k]) for r in data if k < len(r) and r[k]]
            if values:
                out[key] = sum(values) / len(values)
    if out.get("FrameTime"):
        out["fps"] = 1000 / out["FrameTime"]
    return out


def table(columns: dict) -> str:
    keys = ("fps", *ROWS, *CONTROL)
    lines = [f"{'':34}" + "".join(f"{n[:13]:>14}" for n in columns)]
    for key in keys:
        lines.append(f"{key.removeprefix(GT):34}" + "".join(f"{c[key]:14.2f}" if key in c else f"{'-':>14}" for c in columns.values()))
    return "\n".join(lines)


def _process() -> dict:
    """Windows may run a program behind the others slower."""
    try:
        import ctypes
        import os
        kernel, user = ctypes.windll.kernel32, ctypes.windll.user32
        kernel.GetCurrentProcess.restype = user.GetForegroundWindow.restype = ctypes.c_void_p
        kernel.GetPriorityClass.argtypes, user.GetWindowThreadProcessId.argtypes = [ctypes.c_void_p], [ctypes.c_void_p, ctypes.c_void_p]
        names = {0x20: "normal", 0x40: "idle", 0x4000: "below normal", 0x8000: "above normal", 0x80: "high"}
        owner = ctypes.c_ulong()
        user.GetWindowThreadProcessId(user.GetForegroundWindow(), ctypes.byref(owner))
        priority = kernel.GetPriorityClass(kernel.GetCurrentProcess())
        return {"priority": names.get(priority, priority), "in_front": owner.value == os.getpid()}
    except Exception as error:
        return {"error": str(error)}


def run(seconds: float = 6.0, settle: float = 2.0, only: tuple = ()) -> None:
    import unreal

    world = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem).get_game_world()
    if not world:
        raise RuntimeError("not playing")
    tiger = unreal.GameplayStatics.get_actor_of_class(world, unreal.TigerMechanism)
    sun = unreal.GameplayStatics.get_actor_of_class(world, unreal.DirectionalLight)
    light = sun.get_component_by_class(unreal.DirectionalLightComponent) if sun else None
    shade = light.get_editor_property("light_function_material") if light else None
    status = tiger.get_editor_property("show_status")
    pool = "r.RayTracing.ResidentGeometryMemoryPoolSizeInMB"
    size = unreal.SystemLibrary.get_console_variable_int_value(pool)

    def say(line: str) -> None:
        unreal.SystemLibrary.execute_console_command(world, line)

    # name: off, on again
    switches = {
        "no status": (lambda: tiger.set_editor_property("show_status", False), lambda: tiger.set_editor_property("show_status", status)),
        "no sun shade": (lambda: light.set_light_function_material(None), lambda: light.set_light_function_material(shade)),
        "pool 400": (lambda: say(f"{pool} 400"), lambda: say(f"{pool} {size}")),
        "not batched": (lambda: tiger.set_batched(False), lambda: tiger.set_batched(True)),      # to know what a real difference looks like: about +0.6 ms
    }
    if not shade:
        del switches["no sun shade"]
    order = ["all on"]
    for name in switches:
        if not only or name in only:
            order += [name, "all on"]
    folder = Path(unreal.Paths.convert_relative_path_to_full(unreal.Paths.project_saved_dir()))
    before = set((folder / "Profiling/CSV").glob("*.csv"))
    state = {"k": 0, "step": "settle", "t": 0.0}
    RESULT.clear()
    RESULT.update(done=False, level=world.get_name(), process=_process())

    def fresh() -> list:
        return sorted(set((folder / "Profiling/CSV").glob("*.csv")) - before, key=lambda p: p.name)

    def finish() -> bool:
        files = fresh()
        if len(files) != len(order):
            raise RuntimeError(f"{len(files)} files of the profiler for {len(order)} runs")
        got = [means(p) for p in files]
        columns, saved = {}, {}
        for k, name in enumerate(order):
            columns[f"on {k // 2 + 1}" if name == "all on" else name] = got[k]
            if name != "all on":
                saved[name] = {key: round((got[k - 1][key] + got[k + 1][key]) / 2 - got[k][key], 3)
                               for key in ("FrameTime", GT + "UI", GT + "TickActors", GT + "EndOfFrameUpdates") if all(key in got[k + d] for d in (-1, 0, 1))}
        text = table(columns)
        RESULT.update(done=True, saved_ms=saved, files=[p.name for p in files], columns=columns, process_after=_process())
        out = folder / "Bench" / f"parts_{RESULT['level']}_{time.strftime('%H%M%S')}"
        out.parent.mkdir(parents=True, exist_ok=True)
        out.with_suffix(".json").write_text(json.dumps(RESULT, indent=1), encoding="utf-8")
        out.with_suffix(".txt").write_text(f"{RESULT['process']}\n{text}\nsaved, ms: {json.dumps(saved, indent=1)}\n", encoding="utf-8")
        unreal.log(f"[fps] {out}.txt\n{text}")
        return True

    def tick(dt: float) -> bool:
        state["t"] += dt
        name = order[min(state["k"], len(order) - 1)]
        if state["step"] == "settle" and state["t"] > settle:
            say("csvprofile start")
            state.update(step="measure", t=0.0)
        elif state["step"] == "measure" and state["t"] > seconds:
            say("csvprofile stop")
            state.update(step="write", t=0.0)
        elif state["step"] == "write" and state["t"] > 1.0 and (len(fresh()) > state["k"] or state["t"] > 20):
            if name != "all on":
                switches[name][1]()
            state["k"] += 1
            if state["k"] == len(order):
                state.update(step="end", t=0.0)
                return False
            if order[state["k"]] != "all on":
                switches[order[state["k"]]][0]()
            state.update(step="settle", t=0.0)
        elif state["step"] == "end" and state["t"] > 3:
            return finish()
        return False

    def step(dt: float) -> None:
        try:
            if not tick(dt):
                return
        except Exception as error:                       # also when the game has ended
            RESULT.update(done=True, error=str(error))
            unreal.log_error(f"[fps] {error}")
            try:
                say("csvprofile stop")
                for _, back in switches.values():
                    back()
            except Exception:
                pass                                     # nothing is left to put back
        unreal.unregister_slate_post_tick_callback(handle)

    handle = unreal.register_slate_post_tick_callback(step)


if __name__ == "__main__":
    print(table({Path(a).stem.removeprefix("Profile(20").rstrip(")"): means(a) for a in sys.argv[1:]}))
