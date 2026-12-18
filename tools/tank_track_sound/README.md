# tank_track_sound(クラウド側で作った履帯の音・吸気と始動の音)

- まず読むもの: `作業メモ_2026-12-16.md`(数値・根拠・未解決点・UE への組み込み手順)
- 2026-12-17 の修正(集計・大きさ・誘導輪・FEM の収束・共通座標・排気を v1 に): `作業メモ_2026-12-17_修正.md`
- 必要な隣のフォルダ: `../tank_common`(共通の車両座標)、`../tank_engine_v1`(エンジン音 v1、吸気と始動の排気に使う)
- C++ へ移すときの仕様: `INTERFACE.md`
- モード表: `fem/out/MODES.md`
- 試聴: `track_sound/out/*.wav`(17本、同じ倍率)、`engine_start/out/*.wav`(10本)
- 推定値と根拠: `cad/params/running_gear_detail.yaml`, `track_sound/params/track_sound.yaml`, `engine_start/params/intake_start.yaml`

再実行の手順は作業メモの 8 節。
