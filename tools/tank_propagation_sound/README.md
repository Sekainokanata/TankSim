# 音の伝搬の部品(設計書 8章、クラウド側の Python 試作)

2026-12-16 作成。戦車の音源(1 m 位置の音圧 Pa·m)を聴取者の耳まで運ぶ部品です。

| ファイル | 中身 |
|---|---|
| `tprop/atmos.py` | 音速、ISO 9613-1 の空気吸収 |
| `tprop/ground.py` | Miki のインピーダンス、球面波の地面反射係数 Q |
| `tprop/screen.py` | 車体(箱 2 つ)と地形(薄い壁)による回折・遮蔽 |
| `tprop/terrain.py` | 坂と丘(2026-12-30)。C++ の `src/terrain.cpp` と同じ計算と、合わせ先にした放物型方程式の計算 |
| `scripts/terrain_check.py` | その 2 つを 11 通りの地面で比べ、C++ の試験の値を書く(約 15 秒) |
| `tprop/directivity.py` | 排気管・デッキのグリルの指向性 |
| `tprop/ear.py` | 試聴用の簡易な両耳(移植しない) |
| `tprop/render.py` | 発音時刻の幾何、可変遅延(ドップラー)、ブロックごとのフィルタ |
| `scripts/compare_exhaust_bands.py` | 排気だけを代用と v1 で伝搬させ 1/3 オクターブ帯で比べる(2026-12-17、本拠の回答 10)。結果は `out/check/exhaust_bands.json` |
| `tprop/sources.py` | 既存の音のフォルダ(履帯・エンジン代用・補機・駆動系)とエンジン v1(`tank_engine_v1`、既定)を呼んで音源にする。v1 の入口 `engine_v1`、`engine_from_outlets` |
| `tprop/common.py` | 共通の車両座標 `../tank_common/vehicle_frame.yaml` を読む(yaml の `"@..."`) |
| `tprop/_stub_cad.py` | build123d を入れずに履帯の描画を読み込むための空の代役 |
| `params/propagation.yaml` | すべての数値と status・根拠 |
| `scripts/verify.py` | 確認(→ `out/verify_report.json`) |
| `scripts/make_full_mix.py` | エンジン + 履帯 + 駆動系 + 補機の全体ミックス(本拠レビュー v2 T4)。10/30/100 m × 正面・側方・後方 × アイドル・4速・7速の 27 本と、音源ごとの寄与の表(→ `out/full_mix/`、約 6 分) |
| `scripts/make_wavs.py` | 試聴用 WAV(→ `out/common/`, `out/normalized/`, `out/render_report.json`) |
| `INTERFACE.md` | UE5 C++ / Steam Audio への移植仕様 |
| `作業メモ_2026-12-16_伝搬.md` | 作業の記録(変更箇所・数値・推定の根拠・確認・未決の点・PC での組み込み手順) |
| `作業メモ_2026-12-17_座標.md` | 共通座標への移行、デッキ高 1.78 m、v1 の入口、駆動系を通した記録 |
| `ref/` | 設計書 rev 36 と Tiger I の調査報告の写し(ユーザーの添付) |

実行は共有フォルダの外から(numba のキャッシュのため):

```
cd /tmp
python3 /mnt/project-files/tank_propagation_sound/scripts/verify.py
python3 /mnt/project-files/tank_propagation_sound/scripts/make_wavs.py      # 約 7 分
```

必要なもの: numpy, scipy, numba, pyyaml(履帯・エンジン代用・補機・駆動系のフォルダが使う)。
共通の車両座標 `tank_common/` がこのフォルダの隣に要る(別の場所なら環境変数 `TANK_COMMON_DIR`)。既定のエンジン音は隣の `tank_engine_v1/` を使う(無い場所では `--engine-standin`)。
PC へ移すときは `tank_common`、`tank_track_sound`、`tank_aux_sound`、`tank_drivetrain_sound` も同じ親フォルダに置く。
