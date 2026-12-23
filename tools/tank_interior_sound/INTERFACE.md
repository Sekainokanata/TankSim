# 車内音(設計書 9 章)の接続仕様

Python の試作(クラウド)です。PC 側でこのフォルダを `D:\TankSim\tools\tank_interior_sound\` に置き(本拠の並び、2026-12-18。ほかのモジュールも `D:\TankSim\tools\tank_*\` に同じ名前で並べる)、UE と C++ へ移すときの手順と、各部の入出力をまとめます。数値の根拠は `params/interior.yaml`(値ごとに status と source)、`作業メモ_2026-12-16_車内音.md` と `作業メモ_2026-12-17_修正.md`(本拠の修正依頼 5 番と座標の切り替え)にあります。

2026-12-17 の変更: 座標を共通の車両座標へ切り替え(1 節)、駆動系の箱の -18 dB を外した、主クラッチを車内の音源へ移し、ドラム継手 2 つを足した、低域の吸音を上げた(最初の空気のモードの ζ 0.017〜0.028 → 0.033〜0.054)。

## 1. 座標と単位

- 車両座標(m): `../tank_common/vehicle_frame.yaml`(全フォルダ共通、2026-12-17 から)。X = 前(第 1 転輪の軸が 0)、Y = 左(車体中心線が 0、左履帯 +1.411、右履帯 -1.411)、Z = 上(地面 0)。車体モデル(`../tank_hull_model/`、mm)は ÷1000 するだけ。旧座標(左の履帯の中心が 0、車体中心 -1.411)の値は Y に +1.411 を足す。
- 乗員の耳の位置は実行時に `../tank_common/vframe.py` から読む(`tank_hull_model/out/sources.json` の crew_ears、砲塔 0°)。`params/interior.yaml` の crew は控え。音源の位置は各フォルダの値(駆動系 `dtsound.render.POS`、補機 `auxsound.render.POS`、履帯は `_emit` の x, z に左右 ±1.411)をそのまま使う。
- 2026-12-18(v4)から、ハッチの位置と法線、取付点、旋回ポンプの床、起動輪の取付、腕の軸受、頭を出す位置、車体の縁の高さ、車体の内壁の面(板の面と範囲)、遮りの縁は実行時に vehicle_frame から読む(`isound/params.py` の `_apply_frame`、一覧は `FRAME_READ`)。`params/interior.yaml` の同じ値は控え。履帯の力の X の範囲は防火壁の前の面 `hull_inner.firewall_front_x` から `interior.track_force_x_range` の前端まで。車内の値が変わったので、UE で使う伝達関数は `tank_sound_cpp/tools/bake_interior.py` で焼き直す。
- 音源: 単一の信号 = 自由空間で 1 m の音圧 [Pa·m]。力の音源は板に垂直な力 [N]。
- 48 kHz。WAV はすべて同じ倍率(フルスケール = 400 Pa = 146 dB)。ファイル間の大きさの比較がそのまま車内での比較になります。

## 2. 処理の流れ

```
既存の音源(変えずに呼ぶ)                     isound/sources.py
  駆動系 dtsound.render.sources  → 変速機・操向装置の箱、主クラッチ、ドラム継手 L/R など(車内の音源、補正なし)、
                                   最終減速機・前面板(車外)、取付の力(床と前面板への力。2026-12-23 から箱の最初の
                                   壁の振動 260 Hz より上だけ、4 点それぞれ別の位相: sources.mount_filters)
  履帯 tsound.render.render_side → 車外の音源(起動輪・誘導輪・転輪 …、tsound の仮の係数 TRIM を掛ける)。側板の放射の代わりに、
                                   転輪ごとの接触力を下部側面・反対側の側板(トーションバー)・前面板への力にする
                                   (この力には TRIM を掛けず、paths.hull_path_trim_db を掛ける。2026-12-17 本拠の判断、初期値 0 dB・仮)
  エンジン                        → 排気 L/R と吸気(車外): エンジン音 v1(../tank_engine_v1/v1entry、
                                   チェーンの回転数と T_eng から負荷を出す。位置も v1 の値 = vehicle_frame。
                                   2026-12-18 から吸気も v1 の res.intake。v1 が吸気を返さないときだけ estart の吸気)
                                   代用のまま: チェーンの T_eng の脈動 → 取付 → 防火壁・床への力、
                                   estart の 12 気筒 → ブロックの放射(機関室)
                                   2026-12-23 から、エンジン本体の振動(ブロックの放射から出した表面の速さ × 支えのばね、
                                   250 Hz より上)→ 隔壁のくぼみの奥の板の輪(engine_support_ring、板 firewall_recess)と
                                   後ろの柱 2 本(engine_support_post0/1、床、engine_junction): sources.engine_support_forces
  床(板 floor)                   2026-12-23 から補強材入りの底板(paths.GridPanel、横 4 本・縦 2 本、cad/params/hull.yaml)。
                                   旧の 1 枚の板(1 次 24 Hz)は 1 次 140 Hz に。作業メモ_2026-12-23_床とエンジンの経路.md
  閉じたハッチ                    → 2026-12-18 から、閉じたハッチごとに縁のすき間の開口 <名前>_leak(params closed_leak_radius)。
                                   全音源にかかる。ISOUND_HATCH_LEAK=0 で外せる
  補機 auxsound                  → ファン・吸気口(車外)、ファンの歯車箱・発電機(機関室)、
                                   旋回のポンプ・歯車箱・ハンドル(車内)、排煙ファンの入口と出口(砲塔の天井、
                                   2026-12-18、auxsound/smoke_fan.py、場面 smoke_fan)
  武装 ../tank_weapon_sound/out/interior_sources/interior_sources.json(あれば。4.3 節。2026-12-17 v2 から武装スレッドの形式)

伝達関数(isound/paths.py、源 1 つ × 耳 1 つごと、65536 点)
  低い帯(〜650 Hz): 車内の空気のモードの和(cavity.py、ボクセルの有限体積、924〜1100 個、800 Hz まで)
                     0 番目のモードは開口を首とした容積全体の呼吸(ヘルムホルツ)
                     力 → 単純支持の板のモード → 板の面の体積速度 → 空気のモード
                     機関室の音 → 防火壁(質量則で動く板)→ 空気のモード
                     車外の音 → 開口の首(質量 + 放射抵抗)→ 空気のモード
  高い帯(420 Hz〜): 拡散音場のエネルギーの釣り合い(SEA)。直接音 + 耳ごとの残響の尾(帯ごとの T60)
                     開口からの直接音は大きさのある開口(paths.aperture_direct、2026-12-17 v2): 同じ面積の円板を
                     小さな面に分け、各面が Fresnel-Kirchhoff の傾斜係数 ((1+cos)/2)^2 で放射(ka の小さい所は一様)、
                     面ごとの和(パワー)。開口の中の音圧 pf·√τ を上限にして、近くで発散しない
  420〜650 Hz で cos/sin の重みで入れ替え

耳(isound/render.py): 乗員 5 人 × 左右(頭の中心 ±0.08 m)、ハッチの開閉、車長が頭を出した状態、ヘッドフォン
```

## 3. 出力(`out/`)

- `<場面>__<乗員>.wav`: 場面 = idle / drive / shift / traverse / cruise7(7 速 27 km/h)/ cruise8(8 速 37〜40 km/h)、乗員 = commander, gunner, loader, driver, radio_operator。ハッチは閉。
- `drive__<乗員>__hatches_open.wav`: 車長・装填手・操縦手・無線手のハッチを開けて走行。
- `drive__commander_head_out__hatches_open.wav`: 車長がキューポラから頭を出した状態(車外の音の直接音 + 縁の回折 + 車内の漏れ 0.25)。
- `drive__driver__headset.wav`, `drive__commander__headset.wav`: ヘッドフォン(推定の遮音 + インターコムの雑音)。
- `gun__<乗員>.wav`、`gun__<乗員>__loader_hatch_open.wav`: 主砲 Pzgr. 39 の 1 発(6 s、砲塔 0°・俯仰 0°)。ハッチ閉(装填手のハッチは武装の漏れ半径 0.04 m の開口)と装填手のハッチだけ開。
- `mg__<乗員>.wav`: 同軸 MG と車体 MG の 15 発(1.8 s)、ハッチ閉。
- gun と mg の WAV はフルスケール 20,000 Pa(180 dB)。他の場面の 400 Pa とは倍率が違う(render_report.json の full_scale_Pa)。大きいので小さい音量から聞くこと。
- `render_report.json`: ファイルごとの Leq、LAeq、1 秒の最大、オクターブ帯、音源の種類ごとの Leq(drivetrain / engine / track / aux / weapon、`_A` の付いたものは A 特性)、場面の回転数と速度、排気の 1 m の大きさと v1 の負荷(exhaust_L/R_db_1m、v1_load_mean、v1_load_report)、車内の体積・残響時間・最初のモード、使った履帯のフォルダ(track_model)と乗員の位置(crew_positions)。

## 4. UE と C++ へ移すとき

### 4.1 事前計算(PC でも Python のまま回す)

1. `python3 -m isound.cavity`: 車内の空気のモード(`cache/cavity_<形の hash>_800.npz`)。形を変えたら自動で計算し直す(4 コアで 5 分ほど)。
2. 伝達関数を表にして書き出す(未作成。次の作業): 音源の位置の代表点(下の 4.2)× 乗員 5 人 × 左右 × ハッチの状態 → 65536 点のインパルス応答。ハッチの状態は「全部閉」「車長だけ開」「4 つとも開」の 3 つで足りると考える(開口が 1 つでも開くと低い帯の呼吸が大きく変わり、2 つ目からの差は小さい)。

### 4.2 実行時(C++)

- 音源は今のまま(各フォルダの C++ 版)。聞き手が車内にいるときは、Steam Audio の代わりに、音源ごとに 4.1 の応答を畳み込む(分割畳み込み。応答は 1.37 s、残響の尾は耳ごとに共通なので、尾は音源を合計してから 1 回)。
- 代表点: 車内の音源はその位置、力は板ごとに 1〜4 点、機関室は 1 点、車外の音源は「前・中・後 × 左右 + 機関室デッキ + 排気」の 9 点ほどにまとめ、近い点の応答を使う。
- ハッチを開閉するときは 2 つの状態の応答を 0.3 s で入れ替える(半開は面積の比で混ぜる。低い帯は厳密ではない)。
- 車長が頭を出すと、車外の聞き手(Steam Audio、キューポラの上 0.22 m)+ 車内の応答 × 0.25。
- ヘッドフォンは耳の信号に `headset.attenuation_db` の帯ごとの減衰と、300〜3,000 Hz の雑音 62 dB を足すだけ。

### 4.3 武装の車内音の受け口

2026-12-17 v2 から、武装スレッドが作る `../tank_weapon_sound/out/interior_sources/interior_sources.json`(`by: tank_weapon_sound/scripts/make_interior_sources.py`)をそのまま読む(`isound/sources.weapons()`)。形式の説明は json の `how_to_use` と武装の作業メモ 7 章。

- `unit` が Pa*m の音源は車内の 1 m 換算の点音源(int_ac)。位置は `pos_vehicle_by_az["0"]`(砲塔 0°・俯仰 0°)。他の向きは今は使っていない。
- `group: aperture`(`loader_hatch_aperture`)の信号はハッチの外側の自由音場の音圧(Pa)。`paths.Interior.H_aperture` で開口として車内へ入れる。ハッチ閉は json の `radius_m.closed_leak`(0.04 m)の開口、開は params `openings.loader_hatch` の全面積(0.24 m²)。外の板による入射の係数は砲口(vframe.muzzle_position)の向きで `_facing`。
- `group: ventilation`(排煙装置)は信号がないので使っていない。
- 装甲 6 面は武装の側で板の放射音(Pa*m)にしてあるので、車内の板のモデルには通さず点音源として入れている。
- 旧の配列の形式(2026-12-16 版の例)は読まなくなった。

## 5. 依存

- Python 3.11 以上、numpy、scipy、numba、pyyaml(履帯・駆動系・補機と同じ)。`../tank_common/`(vframe.py、vehicle_frame.yaml)。
- `../tank_engine_v1/v1entry`(排気音。C++ の部分を含む)。無いか、環境変数 `ISOUND_ENGINE=standin` のときは前の代用の排気(estart)を使う。
- 計算量(2026-12-18): 音源ごとの畳み込みを並べて回す(環境変数 `ISOUND_WORKERS`、既定 min(コア数, 5))。切り出し全体で 1e-9 Pa 以下の音源は計算しない。
  `python3 -m isound.render <場面> --crew driver` でプレイヤーの乗員だけ計算する。
- 環境変数 `ISOUND_TRACK_ROOT`: 別の tank_track_sound のフォルダを使う(履帯のフォルダを直している最中に、前の完成版で聞くとき)。なければ隣のフォルダ。
- 履帯のフォルダは build123d(CAD)を読み込むが、ここでは配置の数値しか使わないので、入っていなければ空の代わりを入れて読み込む(`sources._stub_build123d`)。
