"""T5 (本拠レビュー v2) — listening copies at -23 LUFS, a 1 kHz calibration tone and
the per-folder table of what 94 dB SPL is in dBFS.

    python3 /mnt/project-files/tank_common/listening/make_listening.py

* Reads the physical-level WAVs of every sound folder (the originals stay as they are).
* Writes a copy of each, gained to -23 LUFS integrated (ITU-R BS.1770-4: K-weighting,
  400 ms blocks with 75 % overlap, absolute gate -70 LUFS, relative gate -10 LU), into
  a `listen_-23LUFS/` folder next to the originals. If -23 LUFS would push the true
  peak (4x oversampled) above -1 dBTP, the peak limit wins and the file is marked as
  not reaching -23 LUFS. Copies are 16-bit PCM, 48 kHz, same channels as the original.
* Mono files are measured as one channel (no +3 dB for dual-mono playback).
* Skipped: copies that are already level-changed (propagation normalized/, weapon
  headphone/) and the weapon interior_sources/ signals (float data in Pa*m for the
  C++ / interior models, not listening files).
* Writes tank_common/listening/: cal_1kHz_peak-20dBFS.wav, listening_report.json,
  校正の表.md, LUFSの表.md.
"""
import json, math, sys
from pathlib import Path
import numpy as np
from scipy.io import wavfile
from scipy.signal import lfilter, resample_poly

PF = Path("/mnt/project-files")
HERE = PF / "tank_common" / "listening"
TARGET, TP_MAX = -23.0, -1.0
FS = 48000
P94 = 2e-5 * 10 ** (94 / 20)          # 1.00237 Pa


def rd(p):
    return json.loads(Path(p).read_text(encoding="utf-8"))


# ----------------------------------------------------------------- WAV sets
def sets():
    """(label, group_key, wav path, gain dBFS/Pa, reported peak Pa or None, out dir)"""
    S = []

    def add(label, gkey, wavs, gain_of, peak_of, out):
        for w in sorted(wavs):
            S.append((label, gkey(w) if callable(gkey) else gkey, w, gain_of(w), peak_of(w), out))

    # engine v1
    d = PF / "tank_engine_v1/sound/out"
    add("エンジン v1", "engine_v1 (全 WAV、1.0 = 4.0 Pa)", d.glob("*.wav"),
        lambda w: -20 * math.log10(4.0), lambda w: None, d / "listen_-23LUFS")
    d2 = d / "wall_loss_runup"
    rep = rd(d2 / "report.json")
    fsP = rep["full_scale_Pa"]
    add("エンジン v1 wall_loss", lambda w: f"wall_loss_runup {w.stem.split('_')[0]} (1.0 = {fsP[w.stem.split('_')[0]]} Pa)",
        d2.glob("*.wav"), lambda w: -20 * math.log10(fsP[w.stem.split("_")[0]]),
        lambda w: rep["files"][w.stem]["peak_Pa"], d / "listen_-23LUFS" / "wall_loss_runup")
    # track + intake start
    d = PF / "tank_track_sound/track_sound/out"
    rep = rd(d / "render_report.json")
    add("履帯", "track", d.glob("*.wav"), lambda w: rep["common_gain_dbfs_per_pa"],
        lambda w: rep["files"].get(w.stem, {}).get("peak_pa"), d / "listen_-23LUFS")
    d = PF / "tank_track_sound/engine_start/out"
    rep = rd(d / "report.json")
    gk = lambda w: "intake" if "intake" in w.stem else "mix"
    add("吸気・始動", lambda w: f"engine_start {gk(w)}", d.glob("*.wav"),
        lambda w: rep[f"common_gain_db_{gk(w)}"], lambda w: None, d / "listen_-23LUFS")
    # drivetrain
    d = PF / "tank_drivetrain_sound/out"
    rep = rd(d / "render_report.json")
    side = lambda w: "interior" if w.stem.endswith("interior") else "exterior"
    add("駆動系", lambda w: f"drivetrain {side(w)}", d.glob("*.wav"),
        lambda w: rep[f"gain_dbfs_per_pa_{side(w)}"],
        lambda w: rep["files"].get(w.stem, {}).get("peak_pa"), d / "listen_-23LUFS")
    # 5th-gear run made for the listening md (make_gear5.py), same gains as the drivetrain folder
    d = HERE / "extra"
    if (d / "gear5_report.json").exists():
        rep5 = rd(d / "gear5_report.json")
        add("駆動系(試聴用の追加)", lambda w: f"drivetrain {side(w)}", d.glob("*.wav"),
            lambda w: rep5["files"][w.stem]["gain_dbfs_per_pa"],
            lambda w: rep5["files"][w.stem]["peak_pa"], d / "listen_-23LUFS")
    # aux
    d = PF / "tank_aux_sound/out"
    rep = rd(d / "render_report.json")

    def akey(w):
        s = w.stem
        grp = "all" if s.startswith("all_") else s.split("_")[0]
        pos = [p for p in ("exterior_rear", "exterior_side", "interior") if s.endswith(p)][0]
        return f"{grp}/{pos}"
    add("補機", lambda w: f"aux {akey(w)}", d.glob("*.wav"), lambda w: rep["gain_dbfs_per_pa"][akey(w)],
        lambda w: rep["files"].get(w.stem, {}).get("peak_pa"), d / "listen_-23LUFS")
    # propagation + full mix
    d = PF / "tank_propagation_sound/out"
    rep = rd(d / "render_report.json")
    add("伝搬", "propagation common", (d / "common").glob("*.wav"), lambda w: rep["common_gain_dbfs_per_pa"],
        lambda w: rep["files"].get(w.stem, {}).get("peak_pa"), d / "listen_-23LUFS")
    rep2 = rd(d / "full_mix/full_mix_report.json")
    add("全体ミックス", "full_mix common", (d / "full_mix/common").glob("*.wav"),
        lambda w: rep2["common_gain_dbfs_per_pa"], lambda w: rep2["files"].get(w.stem, {}).get("peak_pa"),
        d / "full_mix/listen_-23LUFS")
    # weapon
    d = PF / "tank_weapon_sound/out"
    rep = rd(d / "render_report.json")
    add("武装", lambda w: f"weapon {rep['files'][w.stem]['group']}", d.glob("*.wav"),
        lambda w: rep["gain_dbfs_per_pa"][rep["files"][w.stem]["group"]],
        lambda w: rep["files"][w.stem].get("peak_pa"), d / "listen_-23LUFS")
    # interior
    d = PF / "tank_interior_sound/out"
    rep = rd(d / "render_report.json")
    ifs = lambda w: rep["files"].get(w.stem, {}).get("full_scale_Pa", rep["full_scale_Pa"])   # gun/mg: 20 kPa
    add("車内", lambda w: f"interior (1.0 = {ifs(w):g} Pa)", d.glob("*.wav"),
        lambda w: -20 * math.log10(ifs(w)),
        lambda w: rep["files"].get(w.stem, {}).get("peak_Pa"), d / "listen_-23LUFS")
    return S


# ----------------------------------------------------------------- measures
B1 = [1.53512485958697, -2.69169618940638, 1.19839281085285]
A1 = [1.0, -1.69065929318241, 0.73248077421585]
B2 = [1.0, -2.0, 1.0]
A2 = [1.0, -1.99004745483398, 0.99007225036621]


def read(p):
    fs, x = wavfile.read(p)
    assert fs == FS, (p, fs)
    if x.dtype == np.int16:
        x = x / 32768.0
    elif x.dtype == np.int32:
        x = x / 2147483648.0
    else:
        x = x.astype(np.float64)
    return x if x.ndim == 2 else x[:, None]


def lufs(x):
    y = lfilter(B2, A2, lfilter(B1, A1, x, axis=0), axis=0)
    n, step = int(0.4 * FS), int(0.1 * FS)
    if len(y) < n:
        z = np.mean(y ** 2, axis=0)[None, :]
    else:
        idx = np.arange(0, len(y) - n + 1, step)
        c = np.cumsum(np.vstack([np.zeros((1, y.shape[1])), y ** 2]), axis=0)
        z = (c[idx + n] - c[idx]) / n
    lk = -0.691 + 10 * np.log10(np.maximum(z.sum(axis=1), 1e-30))
    g1 = lk > -70
    if not g1.any():
        return -math.inf
    rel = -0.691 + 10 * math.log10(z[g1].sum(axis=1).mean()) - 10
    g2 = g1 & (lk > rel)
    return -0.691 + 10 * math.log10(z[g2].sum(axis=1).mean())


def true_peak(x):
    return 20 * math.log10(max(np.abs(resample_poly(x, 4, 1, axis=0)).max(), 1e-12))


def sample_peak(x):
    return 20 * math.log10(max(np.abs(x).max(), 1e-12))


# ----------------------------------------------------------------- main
def main():
    rows, groups = [], {}
    for label, gkey, w, G, peak_pa, out in sets():
        x = read(w)
        L, TP, SP = lufs(x), true_peak(x), sample_peak(x)
        check = None
        if peak_pa:
            check = round(SP - (G + 20 * math.log10(peak_pa)), 2)
        g = TARGET - L
        for _ in range(4):          # gating depends on the level (quiet parts pass the -70 gate after gain): iterate
            g += TARGET - lufs(x * 10 ** (g / 20))
        reached = True
        if TP + g > TP_MAX:
            g, reached = TP_MAX - TP, False
        y = x * 10 ** (g / 20)
        out.mkdir(parents=True, exist_ok=True)
        q = np.clip(np.round(y * 32767), -32768, 32767).astype(np.int16)
        wavfile.write(out / w.name, FS, q if q.shape[1] > 1 else q[:, 0])
        L2 = lufs(q / 32768.0)
        reached = L2 >= TARGET - 0.1            # peak limit cut it by less than 0.1 LU: counts as reached
        rows.append({"folder": label, "group": gkey, "file": str(w.relative_to(PF)),
                     "listen_file": str((out / w.name).relative_to(PF)),
                     "channels": x.shape[1], "dur_s": round(len(x) / FS, 2),
                     "orig_lufs": round(L, 1), "orig_true_peak_dbtp": round(TP, 1),
                     "gain_db": round(g, 1), "listen_lufs": round(L2, 1),
                     "listen_true_peak_dbtp": round(TP + g, 1), "reached_-23": reached,
                     "gain_dbfs_per_pa_orig": round(G, 2),
                     "94dB_sine_peak_dbfs_in_listen": round(G + g + 20 * math.log10(P94 * math.sqrt(2)), 1),
                     "peak_check_db": check})
        groups.setdefault((label, gkey), G)
        print(f"{rows[-1]['file']}: {L:.1f} LUFS -> {L2:.1f}, gain {g:+.1f}, TP {TP + g:.1f}"
              f"{'' if reached else '  (peak limited)'}{'' if check is None else f', peak check {check:+.2f}'}",
              flush=True)

    # calibration tone: 1 kHz, peak -20 dBFS, 10 s, stereo, 0.1 s fades
    t = np.arange(10 * FS) / FS
    s = 10 ** (-20 / 20) * np.sin(2 * np.pi * 1000 * t)
    f = int(0.1 * FS)
    s[:f] *= np.linspace(0, 1, f)
    s[-f:] *= np.linspace(1, 0, f)
    q = np.round(s * 32767).astype(np.int16)
    wavfile.write(HERE / "cal_1kHz_peak-20dBFS.wav", FS, np.stack([q, q], 1))

    cal = []
    for (label, gkey), G in groups.items():
        pk = G + 20 * math.log10(P94 * math.sqrt(2))
        cal.append({"folder": label, "group": gkey, "gain_dbfs_per_pa": round(G, 2),
                    "94dB_sine_peak_dbfs": round(pk, 2), "94dB_sine_rms_dbfs_re_1": round(G + 20 * math.log10(P94), 2),
                    "cal_tone_spl_db": round(94 + (-20 - pk), 1)})
    (HERE / "listening_report.json").write_text(json.dumps(
        {"made": "2026-12-17", "by": "tank_common/listening/make_listening.py", "target_lufs": TARGET,
         "true_peak_max_dbtp": TP_MAX, "calibration": cal, "files": rows}, ensure_ascii=False, indent=1), encoding="utf-8")

    M = ["# 校正の表(フォルダごとの 94 dB SPL の dBFS)", "",
         "物理レベルの元の WAV に対する値。校正音 `cal_1kHz_peak-20dBFS.wav` は 1 kHz の正弦波で、ピーク −20 dBFS(16 bit、48 kHz、10 s、左右同じ)。",
         "「94 dB SPL のピーク」は、94 dB SPL(1.002 Pa の実効値)の 1 kHz 正弦波をそのフォルダの倍率で書いたときのピーク(dBFS)。",
         "「校正音が表す音圧」は、そのフォルダの WAV を物理レベルで鳴らすために、校正音を何 dB SPL で鳴るよう再生音量を合わせればよいか。",
         "120 dB を超える行は、その音量で再生してはいけない(武装など。物理レベルでの再生はせず、試聴版を使う)。", "",
         "| フォルダ | 倍率のグループ | 倍率 dBFS/Pa | 94 dB SPL のピーク dBFS | 校正音が表す音圧 dB SPL |", "|---|---|---|---|---|"]
    for c in cal:
        M.append(f"| {c['folder']} | {c['group']} | {c['gain_dbfs_per_pa']:+.2f} | {c['94dB_sine_peak_dbfs']:+.2f} | {c['cal_tone_spl_db']} |")
    M += ["", "試聴版(`listen_-23LUFS/`)はファイルごとに倍率が違う。試聴版での 94 dB SPL のピークは `listening_report.json` の "
          "`94dB_sine_peak_dbfs_in_listen` に書いた。"]
    (HERE / "校正の表.md").write_text("\n".join(M) + "\n", encoding="utf-8")

    n_ok = sum(r["reached_-23"] for r in rows)
    T = ["# 試聴版の LUFS の表", "",
         f"全 {len(rows)} 本。{n_ok} 本は −23.0 LUFS(±0.1)。トラックのピーク確認(元の WAV のピークと報告の peak_pa の比)は、履帯だけ約 −1.8 dB ずれる(報告の peak_pa は左右に振り分ける前の和のピークのため)。届かなかった {len(rows) - n_ok} 本は、真のピークの上限 −1 dBTP を優先したもの(下の表)。",
         "測り方は ITU-R BS.1770-4(K 特性、400 ms のブロック、−70 LUFS と −10 LU のゲート)。真のピークは 4 倍のオーバーサンプリング。モノのファイルは 1 チャンネルとして測る。", "",
         "## −23 LUFS に届かなかったファイル", "",
         "| ファイル | 元の LUFS | 試聴版の LUFS | 試聴版の真のピーク dBTP | 足りない分 LU |", "|---|---|---|---|---|"]
    for r in rows:
        if not r["reached_-23"]:
            T.append(f"| {r['file']} | {r['orig_lufs']} | {r['listen_lufs']} | {r['listen_true_peak_dbtp']} | {round(-23 - r['listen_lufs'], 1)} |")
    T += ["", "## 全ファイル", "", "| ファイル | 元の LUFS | 倍率 dB | 試聴版の LUFS | 真のピーク dBTP |", "|---|---|---|---|---|"]
    for r in rows:
        T.append(f"| {r['file']} | {r['orig_lufs']} | {r['gain_db']:+.1f} | {r['listen_lufs']} | {r['listen_true_peak_dbtp']} |")
    (HERE / "LUFSの表.md").write_text("\n".join(T) + "\n", encoding="utf-8")
    bad = [r for r in rows if r["peak_check_db"] is not None and abs(r["peak_check_db"]) > 0.5]
    print(f"done: {len(rows)} files, {n_ok} at -23 LUFS; peak-check mismatches > 0.5 dB: {len(bad)}")
    for r in bad:
        print("  ", r["file"], r["peak_check_db"])


if __name__ == "__main__":
    main()
