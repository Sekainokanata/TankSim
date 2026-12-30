# tiger131-sim

Tiger 131 を基準にした戦車シミュレーション。

**動かし方(キーの一覧): [docs/controls.md](docs/controls.md)**

## 構成
- `cad/` 部品形状を Python (build123d) で生成する。寸法はすべて `cad/params/*.yaml` にあり、各値に出典と確度 (confirmed / derived / conflict / estimated) を付けている。
- `sound/` エンジン音(排気音)の物理モデル。オフライン版(Python)と UE 版(C++)。詳しくは `sound/README.md`。
- 次の段階: Blender で組立・UV・材質・LOD、Unreal Engine で読み込みと物理。

## CAD の実行
```
cd cad
pip install -r requirements.txt
python build.py out
```
`out/` に部品ごとの STEP・GLB・プレビュー PNG と、質量と寸法の出典をまとめた `report.md` ができる。

## 現在の部品(走行装置の試作)
起動輪、履帯リンク、転輪(初期型ゴムタイヤ)、サスペンションアーム、トーションバー。 履板は高さ 100 mm・棒1本、誘導輪は地上 560 mm(2026-12-31 に直した。根拠、検査、戻し方、地面の跡の仕組みは `docs/track_link_2026-12-31.md`)。

## HL 230 エンジン
- `python build_engine.py out` クランク機構(クランク軸、連桿、ピストン)。寸法は `params/engine.yaml`。
- `python build_engine_body.py out` エンジン本体(クランクケース・シリンダー、ライナー、主軸受、ヘッド、カム軸、弁とロッカー、歯車列、はずみ車、ダンパー、吸排気マニホールド)。寸法は `params/engine_body.yaml`。圧縮比と 720° ぶんの部品の重なりも検査し、`out/engine_body/report.md` に書く。
- `python build_engine_aux.py out` エンジンの補機(ファン駆動、磁石発電機、水・油・燃料ポンプ、オイルクーラー、オイルタンク、発電機、始動機、エアフィルター、排気管の覆い、点火線)。先に `build_engine_body.py` を同じ出力先へ実行する。寸法は `params/engine_aux.yaml`、軸の位置と回転比は `tiger_cad/aux_layout.py`。まとめは `docs/engine_aux_cad_2026-12-22.md`。
- `python build_engine_bay.py out` 機関室の壁に付く物(ファンの歯車箱と自在軸、ファンの箱の中の軸、燃料の管)。車両座標。先に上の3つを同じ出力先へ実行する。検査は車体・エンジンのほか、出力先にある走行装置・駆動系・砲塔とも行う。寸法は `params/engine_bay.yaml`。まとめは `docs/engine_bay_cad_2026-12-23.md`。
- `python build_propshaft.py out` エンジンと変速機をつなぐ推進軸2本、砲塔の下の歯車箱、変速機から砲塔への自在軸、旋回床の中央の継手、床下の排水ポンプと切り替えレバー。車両座標。先に `build_engine_body.py` と `build_drivetrain.py` を同じ出力先へ実行する。寸法は `params/propshaft.yaml`。まとめは `docs/propshaft_cad_2026-12-23.md`。
- エンジンの3つは同じ座標系で、`assembly_*.json` の行列をそのまま重ねられる。弁の開きとロッカーの角度は `valve_train.csv`。

## 砲塔
砲塔(Tiger 131 = 初期型): `python build_turret.py out`(出力 `out/turret/`、約3分。`--no-check` で干渉チェック、`--no-render` で画像を省く)。
- 部品 70 種: 装甲、旋回リング(歯車 204 枚、球 158 個)、油圧と手動の旋回装置、主砲と揺架、防盾、俯仰機構、釣合装置のリンク、旋回床。
- `assembly_turret.json` に全部品の位置(車両座標)と関節の軸・歯車比、`poses.json` に旋回・俯仰・後座させた例。任意の姿勢は `tiger_cad/turret.py` の `assembly(State(traverse, elevation, recoil, hand))` で計算する。
- 歯車の形は `tiger_cad/gears.py`、大きい組立の画像は `raster.py`。
- 音響モジュールや車体モデルの値との違いは `docs/turret_findings_2026-12-22.md`。

## 車体
車体(Tiger 131): `python build_hull.py out`(出力 `out/hull/`。検査に約8分、画像に約2分。`--no-check`、`--no-render` で省ける)。
- 部品 84 種: 装甲板、隔壁とくぼみ、底の補強材、乗員の床、天板とハッチ、機関室とラジエーター室(格子、導風板、ラジエーター、ファン)、燃料タンク、マフラー、泥よけ。寸法は `params/hull.yaml`。
- 先に `build.py`、`build_drivetrain.py`、`build_turret.py`、`build_engine_body.py`、`build_engine_aux.py`、`build_engine_bay.py`、`build_propshaft.py` を同じ出力先へ実行しておくと、それらとの当たりも調べる。砲塔は 45° おきに回す。
- `assembly_hull.json` に全部品の位置(車両座標)、開口の位置と大きさ、ほかの組立を車両座標へ置く行列がある。
- 分かったことと残る不確かさは `docs/hull_cad_2026-12-22.md`。

## 外装品
外装品(1943年4月の Tiger 131): `python build_fittings.py out`(出力 `out/fittings/`、検査と画像こみで約2分。`--no-check`、`--no-render` で省ける)。
- 収納箱、ファイフェルのエアフィルターと管、発煙筒、牽引ロープ、予備履板、工具箱、ジャッキ、アンテナなど 51 種。車両座標。先に `build.py` と `build_hull.py` を同じ出力先へ実行する。寸法と出典は `params/fittings.yaml`、まとめは `docs/fittings_2026-12-23.md`。

## 車内の部品
車内の部品と誘導輪のアーム: `python build_interior.py out`(出力 `out/interior/`、検査と画像こみで約1分。`--no-check`、`--no-render` で省ける。`--only=部品,部品` でその部品の当たりだけ調べる)。
- 照準器 TZF 9b、同軸の MG 34、座席、砲の釣合ばね、弾薬箱と弾 92 発、電池と配線など 72 種。車両座標。先に `build.py`、`build_turret.py`、`build_hull.py`、`build_propshaft.py` を同じ出力先へ実行する。寸法と出典は `params/interior.yaml`、まとめは `docs/interior_cad_2026-12-24.md`。

操縦装置、計器盤、ペダル、無線機、車体機銃: `python build_controls.py out`(出力 `out/controls/`、検査と画像こみで約 1.5 分。省き方は同じ)。
- 78 種。`build_drivetrain.py`、`build_fittings.py`、`build_interior.py` のあとに実行する。寸法と出典は `params/controls.yaml`、まとめは `docs/controls_cad_2026-12-30.md`。UE での動きの検査は `python sim/controls_check/check.py`(`build_rig.py` のあと)。

## 1両の組み立て(Blender → UE)
上の12個(`build.py`、`build_engine.py`、`build_drivetrain.py`、`build_engine_body.py`、`build_engine_aux.py`、`build_turret.py`、`build_engine_bay.py`、`build_propshaft.py`、`build_hull.py`、`build_fittings.py`、`build_interior.py`、`build_controls.py`)を同じ `out` へ実行したあとで、
1. `cad/` で `python build_vehicle.py out` … 全部の組立を車両座標の1つの表 `out/vehicle/assembly_vehicle.json` にまとめる(部品、材質、回る物の軸)。
2. Blender で `blender/assemble_tiger131.py` … `blender/tiger131.blend` と `blender/export/tiger131.glb` を作る(glb は git に入れない)。
3. UE エディタの Python で `cad/ue/ue_tiger131.py` … `build()` でレベル `/Game/TankSim/Maps/Tiger131` に取り込み、`check()` と `check_pose()` で全部品の位置を CAD と比べる。

CAD を変えたら同じ順にやり直せばよい。UE の Outliner では `Turret`、`Gun_elevating`、`Gun_recoiling`、`body_*`(駆動系の回る物)がそれぞれの軸を原点に持ち、ローカル Z 軸で回る(`Gun_recoiling` はローカル Z に滑る)。

### 塗装と材質
1943年4月の捕獲のころの塗装、標識、汚れを再現する。値と出典は `cad/params/looks.yaml`、まとめは `docs/looks_2026-12-23.md`。
- 上の1〜3をそのまま行えば付く(`build()` が取り込みのあとで `cad/ue/ue_tiger131_looks.py` の `looks()` を呼ぶ)。色や粗さだけ変えたときは `build_vehicle.py` のあと UE で `looks()` だけでよい。`check_looks()` で全部品の材質と、シェーダーが通ったことを調べる。
- 迷彩、標識、汚れの量か、車両の外形を変えたときは、`cad/` で `python build_looks.py out` を実行して絵(`cad/looks/textures/`)を作り直す(約1分。`embreex` が要る)。
- 新しい部品は、材質の名前から自動で見え方が決まる。変えたいときは `cad/tiger_cad/looks.py` の表に足す。
- UE なしの確認: `python blender/preview_tiger131.py front rear`(`pip install bpy pillow`)。UE と同じ `cad/looks/surface.hlsl` で描く。

### 機構の連動と走行
エンジン、変速機、操向装置、最終減速機、履帯、砲塔の歯車は、CAD の歯数とリンクの寸法のとおりに一緒に動く。車両は履帯が地面をつかむ力で走り、転輪16軸がトーションバーで上下する。
0. 砲、外装品、車体の上の物を変えたときだけ、`cad/` で `python check_clearance.py out --gun`(約4分)… 下げた砲身が当たる角度の表 `params/gun_floor.json` を作り直す([docs/clearance_2026-12-23.md](docs/clearance_2026-12-23.md))。
1. `cad/` で `python build_rig.py out` … CAD の計算から動きの表 `out/vehicle/rig.json` を作り、任意の状態で CAD と比べる(`build_vehicle.py` のあとに実行)。走行の値(質量、ばね、摩擦、制動)は `params/drive.yaml` と `tools/tank_drivetrain_sound/params/drivetrain.yaml` から入る。
2. `cad/` で `python build_course.py out` … 試験場(波形路、片側の起伏、段差 0.5 m と 0.79 m、20° と 30° の坂、横に傾いた路面)を作る。
3. UE の Python で `ue_tiger131.py` の `mechanism()` と `course()` … レベルにアクター `Mechanism`(`Source/TankSim/Mechanism/TigerMechanism.h`)と試験場を置く(試験場の Nanite は切っておく。入れると当たり判定が粗くなり、地面が最大 13 cm 下がる)。`build()` は自動でこれも行う。`check_mechanism()` で全部品の位置と全段・全操向の回転比、`check_drive()` で走行を、再生せずに検査する。

走行の計算 `TigerDrive.cpp` は UE なしでも検査できる(加速、最高速度、段ごとの旋回半径、坂、段差、履帯の形):
`cmake -S sim/drive_check -B sim/out`、`cmake --build sim/out --config Release`、`python sim/drive_check/check.py <drive_check の実行ファイル> cad/out/vehicle/drive.txt`

fps を決めているものと測り方、部品をまとめて描く仕組み(2026-12-24): `docs/performance_2026-12-24.md`。

弾の飛び方・着弾・煙と土ぼこり(2026-12-24): `docs/shots_2026-12-24.md`。値は `cad/params/shots.yaml` → `cad/build_shots.py`、検査は `sim/shot_check/check.py`、材質は `cad/ue/ue_shots.py`。

砲手の照準画面と乗員の視点(2026-12-30): `docs/crew_views_2026-12-30.md`。値は `cad/params/crew.yaml` → `cad/build_crew.py`、検査は `sim/sight_check/check.py`、UE の中の確認は `cad/ue/ue_crew.py`。

再生中のキー(詳しくは [docs/controls.md](docs/controls.md)):
- 走る: `W` アクセル、`S` ブレーキ、`A`/`D` 操向(`Shift` と一緒で小半径、`N` ではその場で旋回)、`G` 自動変速の入切、`1`〜`8`・`N`・`R` 段、`Page Up/Down` 手アクセル、`U`/`O` 操向を保つ(もう一度で小半径)、`Home` 出発点へ戻る。
- 乗員の目: `C` 次の目(照準器 → 砲手 → 車長 → ハッチの外 → 装填手 → 操縦手)、`Shift`+`C` 前の目。照準器ではマウスが手回しハンドル、ホイールが距離、`Z` 主砲と機銃の目盛り、左クリック発砲、右クリック機銃。
- 見る: マウスで回す、ホイールで距離、`V` 車両のカメラと自由なカメラ(`W A S D E Q`)の切替、`H` 外板を隠す・動く部品だけ、`T` 時間 1・1/10・1/100、`M` 音(カメラの位置 → 操縦手の席 → なし)。
- 砲塔: `J`/`L` 油圧旋回、`,`/`.` 手回し旋回、`I`/`K` 俯仰、`F` 発砲、`Y` 次の弾種(徹甲弾 / 榴弾)、`Space` 同軸機銃(押している間)。後ろ向きで砲を下げると空気清浄機や排気管に当たって止まるので、上げてから回す。`B` はファンの段。
- `Mechanism` の `Drive` を切ると、前と同じく台の上でその場で回る。エディタのまま動かすときは `Preview In Editor` を入れる。

推定の値: 変速にかかる時間、後座と復座の時間、摩擦係数、緩衝器とゴムのばね、スイングアームの厚さ 80 mm。地面は固いものとして計算し、土の沈みこみはまだない。地面は 10 cm 間隔で読むので、段差の角では履板が 7〜8 cm、30° の坂を全開で下りきった瞬間には約 12 cm 食い込む。ほかにまだ計算しないもの: 駆動力で張った履帯が転輪を押す力、砲塔の向きによる重心の移動。

### チュニジアの地形
Tiger 131 が 1943年4月に乗り捨てられた Point 174 の周り 2 km 四方を、実際の標高データから作る。UE で `/Game/TankSim/Maps/Tunisia` を開いて再生する(キーは試験場と同じ)。
- `terrain/` で `python fetch.py`、`build_terrain.py`、`make_ground.py`、`make_plants.py`、`make_sky.py`、`fetch_materials.py`、`use_materials.py`(最後の2つは撮影素材を使うときだけ)の順に実行し、UE の Python で `terrain/ue/ue_tunisia.py` の `land()` と `vehicle()`。検査は `check()` と `check_drive()`。車両を取り込み直したら `vehicle()` だけでよい。
- 天気は 1943年4月24日の実際のもの(低い雲、薄い影、西北西の風 5.5 m/s)。UE の Python で `weather("clear")` とすると最初の晴れた空と弱い風に、`weather()` で 4月24日に戻る。
- 値と出典は `terrain/tunisia.yaml`、本物の所と推定の所、出典の表示は [docs/terrain_tunisia_2026-12-24.md](docs/terrain_tunisia_2026-12-24.md)。

### 走行の音
再生中は、エンジン(排気・吸気・本体)、駆動系、履帯、補機の音が走行の計算に追従する。UE の `VehicleSound/DriveSound.cpp` が毎フレームの状態(クランクと左右の起動輪の回転数、燃料の量、クラッチ、段、操向、ブレーキ、転輪16個の上下と荷重)を音のスレッドへ渡し、音の駆動系(`ThirdParty/tanksnd`)はその回転数を両端の条件にして、間のクラッチ・歯車・軸の力を自分で解く。`M` で、カメラの位置・操縦手の席・なしを切り替える。
- 音は画面より約 0.1 秒遅れる(不ぞろいなフレーム時間をならすため)。
- 操縦手の席の音には `ThirdParty/tanksnd/data/interior` が要る(各 PC で焼く。`ThirdParty/tanksnd/INTEGRATION.md` §13)。
- UE なしの検査: `cmake -S sound/drive_check -B sound/out/drive_check`、`cmake --build sound/out/drive_check --config Release`、`python sound/drive_check/check.py <drive_sound_check の実行ファイル> cad/out/vehicle/drive.txt`
- 録音とヘッドホンの最大は、車外 50 Pa、操縦手の席 200 Pa。UE の試験場の走行(2026-12-23、ハッチ閉)では、席の平均が停車中 75 dB、走行中 110 dB(107 dB(A))、最大は変速の 82 Pa。段差 0.5 m は 42 Pa、坂で6速から2速に落とす所は 57 Pa。車外(11 m 後ろ)は停車中 76 dB、走行中 105 dB、最大 30 Pa。録音は `sound/samples/drive_*_2026-12-23c.m4a`。
- 席では床の 25 Hz と 40 Hz の鳴りが変速の音のほとんどを占めていたが、床を補強材入りの板にするなどして直した(25 Hz 帯 112 → 74 dB、40 Hz 帯 119 → 81 dB。`tools/tank_interior_sound/作業メモ_2026-12-23_床とエンジンの経路.md`)。席のエンジンの音は駆動系よりまだ約 20 dB(A) 小さい。
- 段差の所で 356 Pa まで跳ねていたのは、自動変速の間に 0.12 秒だけ全力でかかるブレーキの摩擦音だった(2026-12-23)。摩擦音を約 25 dB 下げ(`tools/tank_drivetrain_sound/作業メモ_2026-12-23_ブレーキの音.md`)、回りすぎを抑えるブレーキは変速中には踏まず、踏み込みに 0.4 秒かけるようにした(`TigerDrive.cpp`)。
- `F` の発砲も車外と操縦手の席の両方で鳴る(2026-12-23)。車外は爆風・弾の衝撃波・砲口のガス、席は砲の機構・薬莢・装填・装甲の響き。11 m 後ろで約 3,800 Pa(166 dB)、席で約 120 Pa。車外は走行の音より 40 dB 以上大きいので、撃った後だけ、強弱の順は残したまま音量を下げる(`VehicleSound/Playback.h`)。周囲からの反響は Point 174 の本物の標高(Copernicus DEM、`tanksnd/data/surroundings.json`)から計算する(2026-12-24、`tools/tank_weapon_sound/作業メモ_2026-12-24_反響と音量.md`)。後座と復座の時間は音の計算に合わせ、次の弾まで 5 秒(推定)。`tools/tank_weapon_sound/作業メモ_2026-12-23_走行中の発砲音.md`
- `Space` で同軸機銃 MG 34(2026-12-24)。車外は 1 発ごとの爆風・弾の衝撃波・反響、席は遊底・排莢・弾帯の音。11 m 後ろで約 108 dB、席で約 121 dB。150 発で弾帯が終わる。`tools/tank_weapon_sound/作業メモ_2026-12-24_同軸機銃.md`
- 着弾の音と、同軸機銃の弾帯の交換の音(2026-12-24)。榴弾の破裂、徹甲弾と機銃弾が土に当たる音、跳弾のうなりが、距離の分だけ遅れて届く(600 m の榴弾は着弾の約 1.8 秒後に 118 dB)。150 発を撃ち終わると席で弾帯を替える音がする。`tools/tank_weapon_sound/作業メモ_2026-12-24_着弾と弾帯.md`
- `Enter` で車体前方の機銃 MG 34、矢印でその向き(2026-12-30)。弾・曳光弾・煙・弾帯は同軸機銃と同じ仕組みで、弾帯は別。`docs/hull_mg_2026-12-30.md`。左右 ±15°、上下 −7〜+20° に振れ、同軸機銃と同時に撃てる。席で約 122 dB。録音は `sound/samples/bow_*_2026-12-30.m4a`。`tools/tank_weapon_sound/作業メモ_2026-12-30_車体機銃.md`
- `Shift`+`X` で手回しの慣性始動機、もう一度でレバー(2026-12-30、`docs/hand_start_2026-12-30.md`)。二人で約 45 秒回し、レバーを入れて掛ける。30 秒より短いと掛からずに止まる。録音は `sound/samples/start_hand_*_2026-12-30.m4a`。`tools/tank_track_sound/engine_start/作業メモ_2026-12-30_手回し始動.md`
- `X` でエンジンの停止と始動(2026-12-23)。始動は電動の始動機(Bosch BPD 6/24)で、クランクの回転は気筒の圧力・圧縮・着火・摩擦の計算(`tanksnd` の `engine_start.hpp`)から出し、画面と音が同じ値を使う(`Mechanism/EngineStart.h`。`tanksnd_start_trace` で作り直す)。始動機は小さく(11 m 後ろで約 50 dB)、掛かった瞬間の排気は約 95 dB、アイドルは約 75 dB
- 段差で履帯と車体が打つ音、履帯が滑って地面をこする音、砲塔を回したときの席の聞こえ方(2026-12-24)。0.5 m の段差では席の 20〜60 Hz が約 110 dB になる。土の上のこすれは小さく、走行音に隠れる。`tools/tank_track_sound/作業メモ_2026-12-24_段差と空転.md`
- 坂と丘(2026-12-30、`docs/hills_squeal_2026-12-30.md`)。車両とカメラの間の地面の高さから、坂での反射と、丘の陰で小さくなる分を計算する。200 m 先で間に 15 m の丘があると、エンジンは 10 dB、主砲は 5 dB 下がる。11 m 後ろのカメラでは差は小さい
- 履帯のきしみ(2026-12-30、同)。乾いたピンとガイド歯の摩擦から計算する。急旋回でよく聞こえ、まっすぐ速く走ると走行音に隠れる。湿った土を走った後の 3 分は小さくなる。大きさは録音 3 本と比べて決めた推定で、部品 VehicleSound の `Squeal Db` で変えられる。録音のように出たり消えたりする(前のようにずっと鳴らすなら `Steady Squeal`)
