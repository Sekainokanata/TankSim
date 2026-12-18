"""fem/out/modes_*.json から モード表 MODES.md を作る。"""
import json, pathlib, numpy as np
OUT = pathlib.Path(__file__).parent / "out"
JP = {"link": "履帯リンク（1枚・自由）", "wheel": "転輪（ゴムタイヤ付き・ハブ固定）",
      "sprocket": "起動輪（ハブ固定）", "idler": "誘導輪（ハブ固定）"}
lines = ["# 固有振動モード表（有限要素法、自動生成）", "",
         "生成: `python3 fem/make_table.py`。元データ: `fem/out/modes_<部品>.json`、形状ベクトル: `shapes_<部品>.npy`。", "",
         "放射重み rad = sqrt(∫(u·n)² dA) × sqrt(σ(f))、σ = 1/(1+(fc/f)²)(2026-12-17 修正、初版は × σ)。1 m の音圧にはさらに sqrt(Q/4π) を掛ける。モード形状は質量正規化。", ""]
for part in ["link", "wheel", "sprocket", "idler"]:
    p = OUT / f"modes_{part}.json"
    if not p.exists():
        lines += [f"## {JP[part]}", "", "（未計算）", ""]; continue
    d = json.load(open(p, encoding="utf-8"))
    f = np.array(d["f_hz"]); rad = np.array(d["rad"])
    lines += [f"## {JP[part]}", "",
              f"要素 {d['elements']:,}、自由度 {d['dofs']:,}、有限要素モデル質量 {d['fem_mass_kg']} kg、"
              f"損失係数 η = {d['eta']}、一致周波数 {d['coincidence_hz']} Hz、計算時間 {d['seconds']} s", ""]
    pts = list(d["gain"].keys())
    lines.append("| # | 周波数 Hz | 放射重み | " + " | ".join(pts) + " |")
    lines.append("|---|---|---|" + "---|" * len(pts))
    for i in range(len(f)):
        g = " | ".join(f"{d['gain'][k][i]:+.3f}" for k in pts)
        lines.append(f"| {i+1} | {f[i]:.1f} | {rad[i]:.4f} | {g} |")
    top = np.argsort(rad)[::-1][:5]
    lines += ["", "放射の大きい上位5モード: " + "、".join(f"#{i+1} {f[i]:.0f} Hz" for i in top), ""]
(OUT / "MODES.md").write_text("\n".join(lines), encoding="utf-8")
print("wrote", OUT / "MODES.md")
