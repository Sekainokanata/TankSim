"""ヘッドホン用の再生レベルへの置き換え(2026-12-17、修正依頼 6)。

物理の音圧 [Pa] の信号はそのまま残し、再生用に
  1. 包絡線(ピーク、先読み付き、戻り env_release)を dB SPL で取る
  2. 表 map_phys_db → map_play_dbfs で「その包絡線の大きさならこの再生ピーク」を引き、
     利得 = 再生 dBFS − 物理 dB を時間とともにかける(なまし gain_smooth)
  3. 最後にピークのリミッター(上限 limiter_ceiling、先読み、戻り limiter_release)
で 16 bit WAV の振幅(±1 = 0 dBFS)にする。表が単調増加なので、物理で大きい音は再生でも大きい。
C++/UE では同じ表と同じ 3 段を実時間で回せばよい(ブロックごとに包絡線を更新するだけ)。
"""
from __future__ import annotations

import numpy as np
from scipy.ndimage import maximum_filter1d
from scipy.signal import lfilter

from .params import FS, P

P_REF = 2e-5


def table():
    return np.asarray(P("playback", "map_phys_db"), float), np.asarray(P("playback", "map_play_dbfs"), float)


def map_db(l_phys):
    """物理のピーク dB SPL → 再生のピーク dBFS(表の線形補間、端は傾きを延長)."""
    x, y = table()
    l = np.asarray(l_phys, float)
    out = np.interp(l, x, y)
    lo, hi = l < x[0], l > x[-1]
    out = np.where(lo, y[0] + (l - x[0]) * (y[1] - y[0]) / (x[1] - x[0]), out)
    out = np.where(hi, y[-1] + (l - x[-1]) * (y[-1] - y[-2]) / (x[-1] - x[-2]), out)
    return out


def _peak_env(a, look, rel):
    """先読み look サンプルの最大値フィルタ → 指数の戻り(瞬時に上がり rel 秒で下がる)."""
    m = maximum_filter1d(a, size=2 * look + 1, mode="nearest")
    k = np.exp(-1.0 / (rel * FS))
    env = np.empty_like(m)
    e = 0.0
    for i, v in enumerate(m):                       # 片側の戻りだけの単純な再帰(長さ数十万でも数秒)
        e = v if v > e else e * k + v * (1 - k)
        env[i] = e
    return env


def to_playback(x_pa):
    """x_pa: (n,) または (n, 2) の物理音圧 [Pa]。返り値: (再生振幅 ±1, 情報 dict)."""
    x = np.atleast_2d(np.asarray(x_pa, float).T).T if np.ndim(x_pa) == 1 else np.asarray(x_pa, float)
    look = max(1, int(P("playback", "lookahead") * FS))
    a = np.abs(x).max(axis=1)
    env = _peak_env(a, look, P("playback", "env_release"))
    l_phys = 20 * np.log10(np.maximum(env, 1e-9) / P_REF)
    g_db = map_db(l_phys) - (l_phys + 20 * np.log10(P_REF))      # 再生振幅 = Pa × 10^(g/20)
    a1 = np.exp(-1.0 / (P("playback", "gain_smooth") * FS))
    g_db = lfilter([1 - a1], [1, -a1], g_db - g_db[0], zi=[0.0 * a1])[0] + g_db[0]
    y = x * (10 ** (g_db / 20))[:, None]
    # 最後のリミッター
    ceil = 10 ** (P("playback", "limiter_ceiling") / 20)
    ya = np.abs(y).max(axis=1)
    over = _peak_env(np.maximum(ya / ceil, 1.0), look, P("playback", "limiter_release"))
    y = y / over[:, None]
    info = {"phys_peak_db_spl": round(float(l_phys.max()), 1),
            "play_peak_dbfs": round(float(20 * np.log10(max(np.abs(y).max(), 1e-12))), 2),
            "map_peak_dbfs": round(float(map_db(l_phys.max())), 2),
            "limiter_max_reduction_db": round(float(20 * np.log10(over.max())), 2)}
    return (y[:, 0] if np.ndim(x_pa) == 1 else y), info
