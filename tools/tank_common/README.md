# tank_common(Tiger 131 の共通の車両座標)

全フォルダ(履帯、駆動系、補機、伝搬、武装、車内、車体、C++)と UE・車両物理が、車両の点の位置をここから読みます。
作成 2026-12-17(本拠の修正依頼 1番)。

| ファイル | 中身 |
|---|---|
| `vehicle_frame.yaml` | 座標の定義、旧座標からの変換式、主な寸法と点(値ごとに単位・status・根拠) |
| `vframe.py` | yaml を読み、旧座標の変換・砲口位置(旋回と俯仰)・`sources.json` の音源位置を返す小さな道具 |
| `作業メモ_2026-12-17_座標.md` | 決めた理由、数値の出どころ、各フォルダの変更点 |

## 1. 共通座標 `vehicle`

- 単位 m、右手系。**X = 前、Y = 左、Z = 上**。
- 原点: **X = 第1転輪軸、Y = 車体中心線、Z = 地面**。
- これは `tank_hull_model` の車体座標(mm)と同じなので、`tank_hull_model/out/sources.json` の `hull_mm` を ÷1000 すればそのまま使えます。
- 砲塔の向き az は 0 が前、上から見て反時計回り(左旋回)が +。俯仰 el は上向きが +。

## 2. 旧座標からの変換

| 旧座標 | 使っていたフォルダ | vehicle への変換 |
|---|---|---|
| 音のフォルダ(m、左履帯の中心 Y = 0、車体中心 -1.411) | 履帯、駆動系、車内、武装、C++、補機と伝搬の旧版 | **Y = y + 1.411**(X、Z はそのまま) |
| 車体(mm) | tank_hull_model | ÷1000 |
| 走行装置 CAD(mm、520 mm 部分の中心 Y = 0、左側) | 本拠 tiger131-sim/cad | X、Z は ÷1000、Y = (y + 1308.5)/1000(右側は符号を反転) |
| UE(cm、左手系) | Unreal Engine | UE_X = 100X、UE_Y = −100Y、UE_Z = 100Z(アクター原点が第1転輪軸の地面のとき) |

注意: 音のフォルダの旧座標の Y = 0 は「725 mm 履帯の中心」です(数値は車体中心 -1.411 で一貫)。補機の旧 yaml に「520 mm 部分の中心」とあったのは書き違いで、走行装置 CAD の原点とは 102.5 mm 違います。

## 3. よく使う値(詳しくは yaml)

| 点 | vehicle 座標 (m) | status |
|---|---|---|
| 左右の履帯の中心 | Y = ±1.411 | confirmed(履帯中心間 2,822) |
| 起動輪軸 | (0.690, ±1.411, 0.797) | confirmed(2026-12-22、旧 Z 0.699) |
| 誘導輪軸 | (−4.2201, ±1.411, 0.670) | estimated(履帯 96 枚の閉合) |
| 第 i 転輪軸 | X = −0.515·(i−1)、Z 0.476 | 間隔 confirmed |
| 車体の天板(機関室デッキ) | Z = **1.800** | confirmed(2026-12-22、旧 1.780) |
| デッキの格子の音源点 | Z = 1.860(天板の 60 mm 上。格子の実際の上面は Z 1.825) | estimated |
| 排気の出口の音源点(マフラー 2 基) | (−4.840, ±0.375, 1.980) | Y confirmed、X・Z estimated |
| 冷却ファンの吹出し(片側 2 基が左右に並ぶ) | (−4.405, ±0.804 と ±1.260, 1.860) | estimated |
| エンジンの吸気の出口(天板の吸気スリット) | (−3.500, 0, 1.870)(天板 1.80 + 風よけフード約 0.07) | estimated |
| 砲塔の旋回軸 | (**−1.928**, 0) | confirmed(2026-12-22、旧 −1.300) |
| 機関室の隔壁 | X = −2.927(中央の下側は 0.130 後ろへくぼむ) | estimated(±0.01) |
| 前面下部の板の下端 | X = 0.383 | confirmed |
| 砲塔の底 / 天板 | Z = 1.810 / 2.625 | derived / confirmed |
| 砲塔のリング歯車のかみ合い / 外殻の放射の点 | (−1.928, 0, 1.810) / (−1.928, 0, 2.218) | estimated / derived |
| 射線高 | Z = **2.195** | confirmed |
| 砲耳 | (−0.748, 0, 2.195) | estimated |
| 砲口制退器の中央(砲塔 0°) | (3.146, 0, 2.195) | estimated(`sources.json` が正) |
| 駆動系の部品(変速機・操向機・ブレーキ・主クラッチ・継手・最終減速機・前面板) | yaml の `drivetrain` 節(2026-12-22 に駆動系 CAD の位置へ変更) | estimated |
| 補機の部品(ファンの吸気格子・ファンの変速機・発電機・旋回ポンプ・旋回機の箱・手回しハンドル) | yaml の `auxiliary` 節(2026-12-22 に砲塔 CAD の位置へ変更) | estimated |

## 4. 使い方

Python:

```python
import sys; sys.path.insert(0, "/mnt/project-files/tank_common")   # PC では D:\TankSim\tools\tank_common
import vframe
F = vframe.load()                       # 環境変数 TANK_VEHICLE_FRAME で別の yaml を指せる
F.value("hull", "deck_z")               # 1.80
F.from_sound_legacy([-3.2, -0.26, 1.95])
F.muzzle_position(az_deg=30, el_deg=5)  # 砲塔と砲の向きを入れた砲口
F.source("exhaust_L", az=0)             # sources.json の音源(÷1000 済み)
F.drivetrain("main_clutch")             # 駆動系の部品の位置 (-0.49, 0, 0.788)
F.drivetrain_positions()                # 駆動系の全部品
```

C++ / UE: yaml の値を読むか、`muzzle_position` と同じ式(砲耳を中心に俯仰 → 旋回軸を中心に旋回)を書いてください。UE に渡すときだけ Y の符号を反転します。

## 5. 値を変えるとき

- 寸法の正は `tank_hull_model/cad/params/hull.yaml` と本拠の `tiger131-sim/cad/params/layout.yaml`、音源位置の正は `tank_hull_model/out/sources.json`。それらが変わったら、この yaml の写しも直してください。
- `schema_version` を上げるのは、座標の定義(原点・向き・単位)を変えたときだけ。

## 試聴(本拠レビュー v2 T5、2026-12-17)

| ファイル | 中身 |
|---|---|
| `listening/make_listening.py` | 全モジュールの WAV の −23 LUFS の試聴版(各フォルダの `listen_-23LUFS/`)、校正音、表を作る(約 5 分) |
| `listening/試聴の手順_2026-12-17.md` | どの WAV を、どの順で、何を聞き比べるか |
| `listening/校正の表.md` | 倍率のグループごとの 94 dB SPL の dBFS |
| `listening/LUFSの表.md` | 試聴版の LUFS と真のピーク、−23 LUFS に届かなかったもの |
| `listening/cal_1kHz_peak-20dBFS.wav` | 校正音(1 kHz、ピーク −20 dBFS) |
| `listening/make_gear5.py`, `listening/extra/` | 5 速の定常の WAV(比べるため) |

## 2026-12-18 追加(本拠レビュー v4)
- 新しい節: armor(板厚)、nose、hull_inner(内壁 = 外形 − 板厚)、interior(車内の点)、mounts、hatches、weapon_interior(武装の車内の取付位置)。
- 値から出せるものは `expr`(または `expr_x/y/z`、`uvw_expr`)に式を書き、`value` と並べている。`F.check()` が全部を照合する(`python3 vframe.py` で確認、合わなければ終了コード 1)。値を変えたら `python3 vframe.py --update` で式のある値を書き直す(2026-12-22 追加)。
- 2026-12-22 に砲塔・駆動系・車体の CAD の寸法へ合わせた。変えた値と根拠は `作業メモ_2026-12-22_CADに合わせた位置.md`。
- 砲塔に付く点は `attach: turret` と `uvw` を持つ。`F.point("hatches", "commander", az)` で旋回後の位置、`F.hatch_normal(name, az)` で法線。
