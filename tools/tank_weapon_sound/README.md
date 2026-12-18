# tank_weapon_sound — 武装の音(設計書 7章)の Python 試作

* `params/weapon.yaml` 数値(すべて value / unit / status / source。推定は根拠つき)
* `wsound/` blast(砲口爆風)、shock(弾道と衝撃波)、gunmech(駐退・閉鎖機・薬莢・装填)、armor(砲塔装甲)、mg34、muzzle_jet(砲口ガスの噴出音)、modal、dsp、render(試聴用、屋外の残響の代用品つき)
* `scripts/render_all.py` 試聴用 WAV 29 本(外部の主砲と MG は残響つき `名前.wav` と自由場の `名前_dry.wav`)と `out/render_report.json`(物理音圧・Leq・倍率)
* `scripts/make_interior_sources.py` 車内に入る武装の音源 27 個 → `out/interior_sources/`(`interior_sources.json` と各音源の float32 WAV。車内スレッドに渡す分)
* `wsound/layout.py` 車内の音源の位置。点の定義は `tank_common/vehicle_frame.yaml` の `weapon_interior`(基準点からのずれだけ)。座標はここで計算する。tank_common が無いと動かない
* `scripts/verify.py` 物理の検算 18 項目 → `out/verify_report.json`
* `INTERFACE.md` UE C++ への移植仕様、`作業メモ_2026-12-16_武装.md` 作業の記録

動かし方(このフォルダで): `python3 -m pip install numpy scipy numba pyyaml` のあと `python3 scripts/render_all.py`、`python3 scripts/verify.py`。

WAV は群ごとに共通の倍率で正規化しています(最大の音が −1 dBFS)。実際の音は耳に危険な大きさなので、再生は小さい音量から始めてください。
`out/headphone/` は 2026-12-17 に加えた聴感上の大きさの版です(全ファイル共通の表で、物理で大きい音ほど大きいまま差を縮める。INTERFACE.md の「ヘッドホン再生」)。こちらも最初は小さい音量から。
