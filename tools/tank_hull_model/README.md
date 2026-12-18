# tank_hull_model(Tiger 131 の車体・砲塔の形状と、放射・爆風の事前計算)

設計書 13章の段階 6(3D モデルからの事前計算)、8.2節(車体による回折の境界要素法)、7.1節(砲口制退器の爆風の流体計算)の作業フォルダです。進み具合と数値の根拠は `作業メモ_2026-12-16_車体.md` と `作業メモ_2026-12-17_修正.md`(制退器の CFD の修正)にあります。

## 1. 座標系と単位(すべてのファイル共通)

- **車体座標(mm)**: X = 前方(原点は第1転輪軸。起動輪軸 X = +690、誘導輪軸 X = -4250)、Y = 左(原点は車体中心線)、Z = 上(原点は地面)。CAD の STEP/STL/GLB はこの座標・mm。
- **走行装置の CAD との関係**: X と Z は同じ。走行装置の CAD の Y = 車体座標の Y - 1308.5(左側)。
- **音のフォルダ(tank_*_sound)との関係**: 単位 m。X と Z は同じ。音のフォルダの Y = (車体座標の Y - 1411) / 1000(左履帯中心が 0、車体中心は -1.411)。
- 砲塔の向き az は上から見て反時計回り(左旋回が +)、0 が前向き。砲塔の旋回軸は X = -1300, Y = 0。

## 2. 形状ファイル(`out/`)

| ファイル | 中身 | 用途 |
| --- | --- | --- |
| `step/hull_armour.step`(stl, glb も) | 車体の装甲板(外形 − 内部空間、リング孔と前方ハッチ孔、隔壁) | 車内音の構造、UE の見た目 |
| `step/hull_outer_envelope.step` | 車体の外形(閉じた立体) | 境界要素法、遮蔽 |
| `step/cavity_driver_compartment / fighting_compartment / engine_compartment .step` | 車体内の空気(前部区画 X > 150、戦闘室、機関室。隔壁 X = -2560) | 車内音(9章) |
| `step/cavity_turret_az000.step` | 砲塔内の空気(砲塔前向き) | 車内音 |
| `step/turret_shell_az000.step`, `mantlet_az000`, `barrel_az000`, `muzzle_brake_az000`, `turret_outer_az000` | 砲塔(側壁 80、前面 100、天板 25、キューポラ)、防盾、砲身、砲口制退器、砲塔の外形 | 構造、境界要素法、UE |
| `step/mufflers.step` | 縦型マフラー 2 基 | 境界要素法、UE |
| `step/running_gear_block_L/R.step` | 履帯・転輪の帯を一つの立体で代用したもの | 境界要素法(音の遮蔽体) |
| `sources.json` | 音源位置と乗員の耳の位置(砲塔 0/90/180/270°)、車体座標 mm と音のフォルダの m の両方 | 全フォルダ |
| `build_report.json` | 質量、空気の体積、側面形状の角の座標 | 検証 |
| `previews/*.png` | 外観図 | 確認 |

作り直すときは `cad/` で `python build_hull.py`、`python sources.py`、`python preview.py 0`(build123d 0.14、`cad/requirements.txt`)。寸法はすべて `cad/params/hull.yaml` にあり、値ごとに確度と根拠を書いています。

## 3. 寸法の確度について(大事)

このクラウドからは tiger1.info の寸法図の画像と D 656/21 の PDF を開けませんでした。そのため、全長 6,316、車体高 1,780、砲塔天板 2,625、射線高 2,195、地上高 470、装甲の厚さと角度、走行装置の配置などの確定値を満たすように、残りの外形(ノーズの高さ、張り出しの下面、砲塔の平面形、防盾など)を写真の比率から推定しています。寸法図(Hull-dims-1〜7、TurretProfileDimensions)を読める環境で `hull.yaml` の推定値を差し替えれば、形状・音源位置・境界要素法の入力がすべて追従します。

## 4. 事前計算の出力

- `bem/` 車体の放射指向性(境界要素法)。音源 19 個 × 1/3 オクターブ帯 25〜250 Hz × 上半球の方位・仰角の表 `bem/tables/directivity.json`。250 Hz 帯まで計算したのは砲塔 0° だけで、砲塔 90/180/270° は 125 Hz 帯まで。詳しくは `bem/README.md` と作業メモの 4 章。
- `cfd/` 砲口制退器の爆風の指向性(圧縮性流体計算)。最新は `cfd/results/far_2026-12-17/blast_directivity.json`(5〜6 m、2026-12-17)で、その `weapon_yaml` を武装の音の weapon.yaml に入れ済み。`cfd/results/blast_directivity.json` は 1 m の初版。詳しくは `cfd/README.md` の 0 章と `作業メモ_2026-12-17_修正.md`。
- どちらもクラウドで計算できる最も粗い妥当な版です。PC で細かくする手順は各 README にあります。
