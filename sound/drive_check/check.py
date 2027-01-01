"""Does the sound follow the driving model?  (numpy only, about a minute)

    python sound/drive_check/check.py <drive_sound_check program> <drive.txt> [out folder]

Runs four scenes side by side and compares what the sound's drivetrain did with what the driving model gave;
the others fire the main gun, twice while driving and once standing (what comes back from the hills), and each
machine gun, stop the engine, start it and drive off, and start it by hand.
"""
import os
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
DATA = HERE.parents[1] / "ThirdParty" / "tanksnd" / "data"
START = "gear=1 auto=1 hold=1 t=1 throttle=1 "
SHOTS = (6.0, 12.0)
STOP, START_AT = 2.0, 7.0
SCENES = {
    "start": ("flat", f"gear=0 hold=1 t={STOP} engine=0 t={START_AT} engine=1 t=12 gear=1 auto=1 throttle=1 t=16 end=1"),
    "hand": ("flat", "gear=0 hold=1 t=1 engine=0 t=3 crank=1 t=18 lever=1 t=28 crank=1 t=62 lever=1 t=74 end=1"),
    "gun": ("flat", "azimuth=20 elevation=3 " + START + "".join(f"t={t} fire=1 " for t in SHOTS) + "t=17 end=1"),
    "echo": ("flat", "gear=0 hold=1 t=3 fire=1 t=6 end=1"),
    "neutral": ("flat", "gear=0 hold=1 t=2 gear=1 t=5 gear=0 t=9 end=1"),
    "coax": ("flat", "gear=0 hold=1 t=2 coax=1 t=3 coax=0 t=5 end=1"),
    "bow": ("flat", "gear=0 hold=1 t=2 bow=1 t=3 bow=0 t=5 end=1"),
    "impact": ("flat", "gear=0 hold=1 t=2 hit=Sprgr:500:40 t=5 hit=Pzgr39:400:-60 t=8 coax=1 belt=0 t=9 belt=8 coax=0 "
               + " ".join(f"t={9.2 + k / 15:.3f} hit=sS:{150 + 7 * (k % 4)}:{k}" for k in range(15)) + " t=12 end=1"),
    "course": ("course", START + "t=26 end=1"),
    "brake": ("flat", START + "t=9 throttle=0 t=9.5 brake=1 t=12 brake=0 throttle=1 t=16 home=1 t=18 end=1"),
    "turn": ("flat", "gear=1 hold=1 t=1 throttle=1 t=4 steer=1 t=6 steer=4 t=8 steer=0 throttle=0 brake=1 t=10 gear=-1 brake=0 throttle=1 "
             "t=13 steer=2 t=15 steer=0 gear=-2 t=18 gear=-3 t=21 end=1"),
    "squeal": ("flat", "squeal=dry gear=1 hold=1 t=0.5 hold=0 cruise=5 t=4 steer=2 t=8 steer=0 cruise=0 throttle=0 brake=0.3 t=11 end=1"),
    "plain": ("flat", "gear=1 hold=1 t=0.5 hold=0 cruise=5 t=4 steer=2 t=8 steer=0 cruise=0 throttle=0 brake=0.3 t=11 end=1"),      # the same without
    "fans": ("flat", "gear=0 hold=1 throttle=0.3 fan=2 t=6 fan=0 t=18 fan=2 t=24 end=1"),
    "hill": ("hill:15", "view=far gear=0 hold=1 t=3 fire=1 t=6 end=1"),
    "open": ("flat", "view=far gear=0 hold=1 t=3 fire=1 t=6 end=1"),                 # the same without
    "slope": ("slope:15", START + "t=16 end=1"),
    "uneven": ("flat", "fps=30 jitter=0.8 " + START + "t=12 end=1"),       # frames of 7 to 60 ms
}


def main() -> int:
    program, drive = (str(Path(p).resolve()) for p in sys.argv[1:3])
    out = Path(sys.argv[3] if len(sys.argv) > 3 else tempfile.mkdtemp())
    out.mkdir(parents=True, exist_ok=True)
    runs = {n: subprocess.Popen([program, drive, str(DATA), "-", str(out / n), g, *e.split()]) for n, (g, e) in SCENES.items()}
    bad = 0

    def check(ok: bool, text: str) -> None:
        nonlocal bad
        bad += not ok
        print("ok  " if ok else "BAD ", text)

    for name, run in runs.items():
        if run.wait():
            check(False, f"{name}: the program stopped")
            continue
        d = np.genfromtxt(out / f"{name}.csv", delimiter=",", names=True)
        raw = np.fromfile(out / f"{name}.wav", "<f4", offset=44).reshape(-1, 2)
        t, off = d["t"], d["rpm"] - d["game_rpm"]
        played = np.fromfile(out / f"{name}_played.wav", "<f4", offset=44).reshape(-1, 2)
        if name == "gun":
            loud = np.abs(raw).max(1)
            for shot in SHOTS:
                i = int(shot * 48000)
                on = i + int(np.argmax(loud[i:i + 24000] > 300))
                peak = loud[i:i + 24000].max()
                check(2000 < peak < 8000 and 0.05 < on / 48000 - shot < 0.12,
                      f"gun: {peak:.0f} Pa at the camera, {1000 * (on / 48000 - shot):.0f} ms after the key (15 m of air: 44)")

                def db(a: float, b: float) -> float:
                    return 10 * np.log10((played[on + int(a * 48000):on + int(b * 48000)] ** 2).mean())
                fall = [db(0, 0.05), db(0.05, 0.1), db(0.1, 0.2), db(0.2, 0.4)]
                check(fall[0] > db(-1, -0.1) + 3 and all(a > b - 0.5 for a, b in zip(fall, fall[1:])),
                      f"gun: played at {', '.join(f'{v:.0f}' for v in fall)} dBFS (to 50, 100, 200, 400 ms); the engine before it {db(-1, -0.1):.0f}")
            check(np.abs(played).max() < 0.85, f"gun: played with room for a mixer ({np.abs(played).max():.2f} of full scale)")
        elif name == "neutral":
            first, later = (float(np.abs(d["prop_torque"][(t > lo) & (t < hi)]).max()) for lo, hi in ((0, 2), (5, 9)))
            check(first < 600 and later < 700, f"neutral: no blow in the shafts as it begins ({first:.0f} N m) and back from first gear, the foot off the clutch ({later:.0f} N m)")
            check(d["clutch"][t > 8.5].min() > 0.99, "neutral: the clutch is closed in the end")
        elif name == "echo":
            on = int(np.argmax(np.abs(raw).max(1) > 300))

            def heard(x: np.ndarray, a: float, b: float) -> float:
                return 10 * np.log10((x[on + int(a * 48000):on + int(b * 48000)] ** 2).mean() + 1e-20)
            steps = [(0, 0.05), (0.05, 0.1), (0.1, 0.2), (0.2, 0.4), (0.4, 0.8), (0.8, 1.6)]
            hills, out_loud = ([heard(x, *s) for s in steps] for x in (raw / 2e-5, played[96:]))
            before = heard(raw / 2e-5, -0.5, -0.1)
            check(all(a > b + 1 for a, b in zip(out_loud, out_loud[1:])) and hills[3] > before + 12 and hills[4] > before + 5,
                  f"echo: {', '.join(f'{v:.0f}' for v in hills)} dB up to 1.6 s after the shot, idling {before:.0f}; "
                  f"played at {', '.join(f'{v:.0f}' for v in out_loud)} dBFS")
        elif name in ("coax", "bow"):
            loud = np.abs(raw).max(1)
            on, i = [], 0
            for i in np.flatnonzero(loud > 0.4 * loud.max()):
                if not on or i - on[-1] > 1440:
                    on.append(i)
            gap = np.diff(on) / 48
            check(len(on) in (15, 16) and 60 < gap.min() and gap.max() < 73 and 20 < loud.max() < 120,
                  f"{name}: {len(on)} rounds in a second, {gap.min():.0f} to {gap.max():.0f} ms apart, {loud.max():.0f} Pa behind the turret; "
                  f"played up to {np.abs(played).max():.2f}")
        elif name == "impact":
            def loud(a: float, b: float) -> float:
                return float(np.abs(raw[int(a * 48000):int(b * 48000)]).max())
            i = int(2.5 * 48000)
            on = 2.5 + np.argmax(np.abs(raw[i:]).max(1) > 5) / 48000
            check(10 < loud(3, 4) < 100 and 1.45 < on - 2 < 1.65,
                  f"impact: a high-explosive shell 512 m away is heard after {on - 2:.2f} s with {loud(3, 4):.0f} Pa; idling {loud(1, 2):.1f}, shot into the soil {loud(6, 7):.1f}")
        elif name == "fans":
            def tone(a: float, b: float) -> float:         # dB(A) is mostly the engine: only the blade passing of the fans
                x, f0 = raw[int(a * 48000):int(b * 48000), 0], 8 * np.median(d["rpm"][(t > 5) & (t < 6)]) / 60 * 1.5 * 124 / 110 * 70 / 66
                power, f = np.abs(np.fft.rfft(x * np.hanning(len(x)))) ** 2, np.fft.rfftfreq(len(x), 1 / 48000)
                near, wide = np.abs(f - f0) < 6, (np.abs(f - f0) > 15) & (np.abs(f - f0) < 60)
                return 10 * np.log10(power[near].max() / power[wide].mean())
            at = [float(d["fans"][np.searchsorted(t, x)]) for x in (5.9, 6.5, 8, 17.5, 19, 23.5)]
            check(at[0] > 0.97 > at[1] > at[2] > 0.05 > at[3] and at[3] < at[4] and at[5] > 0.97, "fans: share of their speed "
                  + " ".join(f"{x:.2f}" for x in at) + " (in, 0.5, 2, 11.5 s after the clutch goes out, 1 and 5.5 s after it comes in)")
            check(tone(3, 5.5) > tone(14, 17.5) + 6, f"fans: tone of the blades {tone(3, 5.5):.0f} dB over its surroundings, {tone(14, 17.5):.0f} with the clutch out")
        elif name == "start":
            def level(a: float, b: float) -> float:
                return 10 * np.log10((raw[int(a * 48000):int(b * 48000)] ** 2).mean() / 4e-10 + 1e-9)
            idle, silent, turning, running = level(1, 2), level(5, 6.5), level(7.5, 7.9), level(8.2, 8.8)
            check(silent < 20 and silent < turning < idle < running,
                  f"start: idling {idle:.0f} dB, off {silent:.0f}, the starter turns {turning:.0f}, the engine catches {running:.0f}, idling again {level(10.5, 11.5):.0f}")
            check(abs(level(10.5, 11.5) - idle) < 3, "start: idles as before")
        elif name == "hand":
            def rpm(a: float, b: float) -> float:
                return float(d["rpm"][(t > a) & (t < b)].max())
            check(20 < rpm(18, 20) < 120 and rpm(21, 60) < 5, f"hand: {rpm(18, 20):.0f} rpm after 15 s at the crank, too little: the engine stands again")
            check(rpm(62, 66) > 900 and abs(rpm(72.5, 73.5) - 800) < 60, f"hand: {rpm(62, 66):.0f} rpm after 34 s more, then it idles at {rpm(72.5, 73.5):.0f}")
        else:
            check(bool(np.isfinite(raw).all()) and 1 < np.abs(raw).max() < (500 if name in ("hill", "open") else 100), f"{name}: highest pressure {np.abs(raw).max():.1f} Pa")
            check(np.abs(played[96:] - raw[:-96] / 50).max() < 1e-4 or np.abs(raw).max() > 37, f"{name}: played as it is")
        check(np.sqrt((off**2).mean()) < 40 and np.abs(off).max() < 200,
              f"{name}: engine speed off by {np.sqrt((off**2).mean()):.0f} rpm rms, {np.abs(off).max():.0f} at most")
        check(np.abs(d["speed"] - d["game_speed"]).max() < 0.01, f"{name}: track speed off by {np.abs(d['speed'] - d['game_speed']).max():.4f} m/s at most")
        if name in ("course", "uneven", "turn"):
            blows, due, hits, wrong = (int(d[c][-1]) for c in ("blows", "due", "hits", "wrong_hits"))
            check(due == hits > 0 and wrong == 0, f"{name}: the track met the ground {blows} times, {blows - due} of them together with a harder "
                  f"one at the same place; {hits} heard, {wrong} of them wrong")
        if name == "course":
            i = int(np.argmin(d["accel_x"]))
            step = 48000 * t[i] + np.arange(-2400, 9600)
            low = np.convolve(raw[step.astype(int)].mean(1), np.ones(240) / 240, "same")       # below 100 Hz
            check(d["accel_x"][i] < -8 and 55 < d["x"][i] < 57.5, f"course: runs into the step at {d['x'][i]:.1f} m with {-d['accel_x'][i]:.0f} m/s2 ({np.abs(low).max():.1f} Pa of thump)")
        if name == "open":
            behind = np.fromfile(out / "hill.wav", "<f4", offset=44).reshape(-1, 2)
            less = [10 * np.log10((behind[int(a * 48000):int(b * 48000)] ** 2).mean() / (raw[int(a * 48000):int(b * 48000)] ** 2).mean()) for a, b in ((1.5, 3), (3.4, 4.2))]
            check(less[0] < -8 and less[0] < less[1] - 3 and less[1] < -4, f"hill: 15 m between take {-less[0]:.0f} dB of the engine, {-less[1]:.0f} dB of the gun")
        if name == "plain":
            ours = np.fromfile(out / "squeal.wav", "<f4", offset=44).reshape(-1, 2)
            more = [10 * np.log10(((ours - raw)[int(a * 48000):int(b * 48000)] ** 2).mean() / (raw[int(a * 48000):int(b * 48000)] ** 2).mean() + 1e-9) for a, b in ((5, 8), (10, 11))]
            check(-15 < more[0] < 10, f"squeal: {more[0]:+.0f} dB against the rest in the tight turn")
            check(more[1] < -20, f"squeal: gone when it stands ({more[1]:+.0f} dB)")
        if name == "turn":
            curve, straight = (d["slide"][(t > a) & (t < b)].mean() for a, b in ((4.8, 5.9), (2.5, 3.9)))
            check(curve > 0.03 > 0.005 > straight, f"turn: the tracks slide over the ground at {curve:.3f} m/s in the curve, {straight:.3f} straight on")
        late = t - d["game_t"]
        check(late[200:].max() < 0.08, f"{name}: the sound is {1000 * late[200:].mean():.0f} ms behind the game, {1000 * late[200:].max():.0f} at most (without the blocks ahead)")
        waits = []
        for k in np.flatnonzero(np.diff(d["game_gear"])) + 1:
            hit = np.flatnonzero(d["gear"][k:] == d["game_gear"][k])
            if t[-1] - t[k] > 1:
                waits.append(t[k + hit[0]] - t[k] if len(hit) else 99)
        check(max(waits, default=0) < 0.8, f"{name}: {len(waits)} shifts, claws in after {max(waits, default=0):.2f} s at most")
        # after "home" the sound has to come from the new place first
        jumps = t[np.flatnonzero(np.abs(np.diff(d["x"])) > 1)]
        quiet = np.array([np.sqrt((raw[i:i + 480] ** 2).mean()) for i in range(48000 // 4, len(raw) - 480, 480)
                          if not any(-0.02 < i / 48000 - j < 0.1 for j in jumps)])
        check(name in ("start", "hand", "hill", "open") or quiet.min() > 1e-3, f"{name}: no hole (quietest 10 ms: {20 * np.log10(quiet.min() / 2e-5):.0f} dB)")
        # while the clutch closes the engine pushes the vehicle, not the other way round (50 ms means: the
        # backlash lets the shaft swing back for some milliseconds)
        closing = (d["clutch"] > 0.2) & (d["clutch"] < 0.9) & (d["fuel"] > 0.95) & (d["gear"] == d["game_gear"]) & (d["gear"] > 0)
        if closing.sum() > 50:
            push = np.convolve(d["prop_torque"], np.ones(10) / 10, "same")[closing]
            check(push.min() > 0, f"{name}: the shaft pushes with {push.mean():.0f} N m while the clutch closes, {push.min():.0f} at least")
        # the engine's load follows the throttle while the clutch is closed
        pulls = (d["clutch"] > 0.99) & (d["fuel"] > 0.95)
        if pulls.sum() > 50:
            check(d["load"][pulls].mean() > 0.85, f"{name}: engine load {d['load'][pulls].mean():.2f} at full throttle")
    print("all ok" if not bad else f"{bad} bad", "-", out)
    return bad != 0


if __name__ == "__main__":
    os.environ.setdefault("OMP_NUM_THREADS", "1")
    raise SystemExit(main())
