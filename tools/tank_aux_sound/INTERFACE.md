# 接続仕様(補機の音 → UE C++)

2026-12-16 クラウド側スレッド作成。設計書 6章「補機音」のうち、冷却ファン、砲塔旋回(油圧と手動、砲塔リング)、発電機の Python オフライン版を UE の C++ に移すための仕様です。
始動機(慣性始動機・電動セルモーター)は `../tank_track_sound/` 側で作成済みなので、ここには含みません。ハッチ・レバー・弾薬ラックは部品の 3D モデルができてから作ります(下の 6章)。

共通は `../tank_drivetrain_sound/INTERFACE.md` と同じです。48 kHz、256 サンプルのブロック。各音源はモノラルの「1 m 位置での音圧 [Pa·m]」を出し、
UE では音源ごとに位置を持つ発音体(USynthComponent か MetaSounds のカスタムノード)に流します。距離・遮蔽・反射は Steam Audio。
`render.py` の `mix()` は試聴用の代用なので、UE には移植しません。座標は 2026-12-17 から**共通の車両座標**(`../tank_common/vehicle_frame.yaml`: X 前向き・第 1 転輪の軸が原点、Y 左向き・**車体中心線が 0**、Z 上向き・地面 0、m)。旧座標(左履帯の中心が 0、車体中心 −1.411)の値は Y に 1.411 を足すと共通座標。`params/auxiliary.yaml` の位置は `"@engine_deck.fan_outlets"` のように共通ファイルを指す。

---

## 1. 処理の流れ

```
エンジン回転 ω_e [rad/s](サンプルごと、エンジン音側から)
ファンの段(1/2、停車中に切替) と 左右の継手の指令(0/1)
砲手の旋回ペダル(−1..1)、手動/油圧の切替、手回しハンドルの角度、固定ピンの操作
   │
   ├─ FCoolingFans::Process        ← fan.py render
   │     左右の滑り継手(numba の _side_dynamics、1 サンプルずつ) → ファン回転
   │     羽根通過音(8 枚 × 次数 1..6)+ 1/3 オクターブ 29 帯の広帯域音(相似則)
   │     → 吹出し口 4 個・吸気口 2 個・ファン駆動の変速機 1 個
   ├─ FTraverseSound::Process      ← turret.py render
   │     FTraverseMechanics::Step(_mech、状態 9 個、1 サンプルずつ)
   │     → ポンプ・モーターの脈動、安全弁、平歯車、ウォーム、リングの接触力、軸受、チェーン、ロックピン
   │     → 各部の FModalBank → 音源 4 個
   └─ FGeneratorSound::Process     ← generator.py render
         溝・整流子・冷却ファン・逆流遮断継電器 → 音源 1 個
```

## 2. クラス構成(Python → C++ の対応)

| Python | C++(案) | 状態 | 処理 |
|---|---|---|---|
| `fan._side_dynamics` | `FFanClutchSide` | ファン角速度、固着フラグ | 片側 2 基分。滑り継手(容量 140 N·m)、空力トルク T = 2·K·ω²。固着中は駆動側と同じ速度 |
| `fan.render` の羽根通過音 | `FFanTones` | 位相 6 本 + 揺らぎの低域ノイズ | p_k = k·B·Ω·T·σ_k /(4πc)(Lowson の歪み音)。σ_k は yaml `fan.distortion` |
| `dsp.BandNoiseBank` | `FThirdOctaveNoise` | 29 帯の 4 次バンドパスの状態 | 帯ごとの電力をブロック単位で与え、ブロック内は直線補間 |
| `fan.render` の広帯域 | `FFanBroadband` | なし | Lw = Lws + 10 log Q + 20 log Δp を回転の 5 乗で換算、放物線の帯域形状、ラジエーター(低 2 dB / 高 9 dB)とグリル(2 dB)の減衰、ラジエーター後の乱流 +3 dB、格子の自己騒音(V⁶、St 0.2) |
| `fan.render` の変速機 | `FFanGearbox` | 位相 2 本 | かさ歯車 2 対の噛合い力 = 静的な歯の荷重 × 5 % + 伝達誤差の下限 → 箱のモード |
| `turret._mech` | `FTraverseMechanics::Step` | th_t, w_t, th_w, w_w, p, e(+ 出力 3 つ) | ウォーム軸と砲塔の 2 自由度、歯の遊び 0.2 mrad と噛合い剛性の脈動、ウォームの自己保持(摩擦係数は速度で 0.12 → 0.05)、油圧の圧力の微分方程式(漏れ・安全弁 4 MPa)、ペダル → 偏心量のサーボ(時定数 0.12 s、速度制限)、Karnopp の静止摩擦 |
| `turret._ripple_force` | `FVaneRipple` | 位相 1 本 | ベーン 9 枚 × 回転の 1..6 次。力 = Z₀·ΔQ·面積 + ベーンの接触力 |
| `turret.render` の安全弁 | `FReliefValve` | 位相 1 本 + 帯域フィルタ | 開いた流量に応じて 620 Hz の笛と 1.5〜11 kHz の流れの音 |
| `turret.render` のリングと軸受 | `FRingBearing` | 高域フィルタ 1 つ + 乱数 | 接触トルクの変動分 / ピッチ半径 → 砲塔のモード。球 113 個の通過に比例した確率で砂粒の衝撃、転動の帯域ノイズ |
| `turret.render` の手動 | `FHandwheel` | 角度の積算 | チェーンのローラーの衝撃(16 歯と 18 歯)、ロックピンの穴の板のクリック(40 / 回転)、ピンの抜き差し |
| `generator.render` | `FGeneratorSound` | 位相 1 本、継電器の状態 | 溝 15 × n、整流子 30 × n、冷却ファン 11 枚、継電器(エンジン 950 rpm で入り、855 rpm で切れる) |
| `smoke_fan.render` | `FSmokeFanSound`(2026-12-18 新設) | 回転の角速度、羽根の位相、帯域ノイズと箱のモードの状態 | 砲塔の排煙装置。24 V の直流電動機で羽根 6 枚を直結(2,800 rpm、BPF 280 Hz)。回転は J dω/dt = T_m(1 − ω/ω_nl) − Kω² − bω(入れて 0.59 s で 63 %、切って 3 s で半分)。広帯域は冷却ファンと同じ相似則(Lw 76.5 dB)、羽根通過音 3 次まで、整流子 12 片のブラシの打撃とトルクの脈動 → 筐体の箱のモード、スイッチの音 |
| `modal.Bank` | `FModalBank`(履帯・駆動系と同じもの) | モードごとに過去値 3 つ | 2 極の速度共振器、出力 = ρc·½·Σ rad_i·v_i。ここで `ring_modes`(リングの面内曲げ)を追加 |

## 3. 入力

| 名前 | 単位 | 説明 |
|---|---|---|
| `EngineRadPerSec` | rad/s | サンプルごと(ブロック内は補間)。ファン・ポンプ・発電機はすべてこれに比例 |
| `FanStage` | 1 / 2 | 停車中にだけ切替(エンジン回転中の切替は不可、設計書の通り)。比は 1.1956 / 1.7934 |
| `FanClutchL`, `FanClutchR` | 0..1 | 滑り継手の指令。1 = 接続。内部で 0.35 s のランプ |
| `TraversePedal` | −1..1 | 砲手のペダル。+ = 右回り。偏心量の指令 = ペダル × 6 mm |
| `TraverseManual` | 0 / 1 | 1 = 手動(油圧モーターを切り離す) |
| `HandwheelAngle` | rad | 手回しハンドルの角度(手の動き)。腕の剛性 300 N·m/rad で軸を引く |
| `LockPinEvent` | イベント | `release` / `snap`(固定ピンの抜き差し、時刻) |
| `SmokeFanSwitch` | 0 / 1 | 排煙装置のスイッチ(サンプルごと)。エンジンと関係なく回る(電池・発電機の 24 V) |
| `TurretAzimuthRad` | rad | 排煙装置の位置を回すため(砲塔といっしょに回る。+ = 左旋回) |

## 4. 出力(音源と位置、m)

| 音源 | 位置 (X, Y, Z) | どこで聞こえるか |
|---|---|---|
| `fan1_outlet` 〜 `fan4_outlet` | (−3.20, +1.151), (−3.95, +1.151), (−3.20, −1.151), (−3.95, −1.151)、Z 1.84 | 後部デッキの吹出しグリル。車外は直接、車内は屋根と隔壁越し |
| `fan_inlet_L`, `fan_inlet_R` | (−2.70, +1.151 / −1.151, 1.84) | 冷却室前寄りの吸気グリル(ラジエーター越しに聞こえる側) |
| `fan_gearbox` | (−4.40, 0, 1.10) | エンジン室の中。車外へはグリル越し |
| `turret_ring` | (−1.30, 0, 1.79) | 旋回リング歯車とピニオンのかみ合い・玉軸受(リングのモード)。リングの高さ。車内にも車外にも放射(2026-12-17 新設) |
| `turret_shell` | (−1.30, 0, 2.208) | 砲塔の外殻(側板 80 mm 3 面・天板 25 mm のモード)。外殻の重心付近(底 1.79 と天板 2.625 の中間)。車内にも車外にも放射 |
| `traverse_pump` | (−1.30, 0.211, 0.65) | 砲塔の床(バスケット)のポンプ。ほぼ車内の音 |
| `traverse_gearbox` | (−0.55, 0.611, 1.55) | 砲手の右手前の旋回の箱(モーター・平歯車・ウォーム) |
| `handwheel` | (−0.80, 0.461, 1.30) | 手回しハンドルの箱(チェーン・ロックピン) |
| `generator` | (−2.90, 0, 1.20) | エンジン室の中 |
| `smoke_fan_inlet` | (−2.25, −0.45, 2.525)(砲塔 0°) | 排煙装置の吸い込み側と電動機。砲塔の中、天板の 0.10 m 下。車内は直接、車外は天板越し |
| `smoke_fan_outlet` | (−2.25, −0.45, 2.675)(砲塔 0°) | 吹き出し側。天板の上、蓋の下。車外は直接、車内は天板越し |

(2026-12-17)デッキのグリルの音源点は Z 1.84 m(デッキ高 1.78 m、Hamby の車体高。旧 1.95 m は誤り)の 60 mm 上で、`tank_hull_model/out/sources.json` の値と同じ。
砲塔の X は共通ファイルの旋回軸 −1.30(旧 −1.25)。2026-12-17(本拠レビュー v2 T3)から砲塔は 2 つの音源: リングのかみ合い `turret_ring`(1.79 m)と外殻 `turret_shell`(2.208 m)。同じ力・同じモードを、モードの組(リング / 側板と天板)で分けただけなので、2 つを足すと旧 `turret_shell` と同じ信号になる(差 1e-15)。全部の位置は `tank_common/vehicle_frame.yaml` の `turret` と `auxiliary` 節が正で、`params/auxiliary.yaml` は "@…" で読むだけ。試聴用の車内の耳は sources.json の砲手の耳 (−0.85, 0.52, 2.05)(旧 (−0.85, 0.40, 1.45) は座席の高さが低すぎた)。

排煙装置の位置は武装スレッドの `tank_weapon_sound/out/interior_sources/interior_sources.json` の `turret_fan`(砲塔の座標 u −0.95、v −0.45、天板 2.625)を読み、`smoke_fan.positions(az)` で砲塔の向きに回す(vehicle_frame.yaml の turret_local の式。json の 0/90/180/270° の値と一致を確かめた)。json が無いときは yaml の控えの値。

位置はすべて推定です(`params/auxiliary.yaml` の status 欄)。3D モデルができたら置き換えてください。

## 5. エンジン音との接続

- 入力はエンジンの角速度だけです。v1(EngineCrankDriver 系)から毎ブロック ω_e をもらえば動きます。
- ポンプはエンジンが回る間は常に回り、偏心量 0 でもベーンの接触の小さな音が出ます(設計書 6章)。
- ファンの羽根通過音はエンジン回転の 9.56 次(1段)/ 14.35 次(2段)。点火の 6 次の整数倍にならないので、エンジン音とは別の音程として聞こえます。

## 5.1 エンジンへの負荷(冷却ファンと発電機の軸動力、2026-12-18)

本拠レビュー v3 で、v1 の負荷に補機の分を足すことになった。値は `params/auxiliary.yaml` の次の項目、計算は `auxsound/load.py`(numba も音のコードも読まないので単独で import できる)。

| 項目 | 値 | 意味 |
|---|---|---|
| `fan.ref_flow` × `fan.ref_dp` / `fan.efficiency` | 3.5 × 1200 / 0.55 = 7,636 W | 1 基の空力の軸動力(ファン 3,587 rpm = 1 段目・エンジン 3,000 rpm) |
| `fan.shaft_power_ref` | 7,636 W | 上の確認用の写し(load.py が一致を確かめる) |
| `fan.ratio_flange` × `ratio_shaft_to_main` × `ratio_main_to_fan` | 1.1956 / 1.7934 | エンジン → ファンの回転比(1 段目 / 2 段目) |
| `fan.count` | 4 | 片側 2 基ずつ、クラッチは片側に 1 つ |
| `fan.drive_efficiency` | 0.96 | フランジ → ファンの歯車 2 段 |
| `generator.electrical_power` / `generator.efficiency` | 700 / 0.60 = 1,167 W | 継電器が閉じている間(エンジン 950 rpm 以上、開くのは 855 rpm 未満) |
| `generator.no_load_power` | 60 W(2,000 rpm、回転に比例) | 継電器が開いている間 |

```python
import sys; sys.path.insert(0, "/mnt/project-files/tank_aux_sound")
from auxsound import load as AL
T_aux = AL.crank_torque(rpm, stage=1)               # N·m、配列可。clutch=(左, 右) で 0/1、gen_on で継電器を上書き
P_aux = AL.shaft_power(rpm, stage=1, parts=True)    # {"fan", "generator", "total"} W
```

ファン 4 基の軸動力 ∝ ファン回転の 3 乗(Q ∝ n、Δp ∝ n²)。`fan.py` の `K_AERO` と同じ式。定常の値で、クラッチが滑っている間(入れた直後 0.35 s)はその側が `clutch_capacity` × 駆動側の角速度を取る(`fan.render` が 1 サンプルごとの滑りの仕事率を返す)。

| エンジン rpm | 1 段目 合計 kW | トルク N·m | 2 段目 合計 kW | トルク N·m |
|---:|---:|---:|---:|---:|
| 800 | 0.63 | 7.5 | 2.06 | 24.6 |
| 1,000 | 2.34 | 22.4 | 5.14 | 49.1 |
| 1,500 | 5.14 | 32.7 | 14.59 | 92.9 |
| 2,000 | 10.59 | 50.6 | 32.98 | 157.5 |
| 2,500 | 19.58 | 74.8 | 63.30 | 241.8 |
| 3,000 | 32.98 | 105.0 | 108.53 | 345.5 |

(`python3 -m auxsound.load` で同じ表が出る。ファンの段は本拠が決める。上の値は全部推定)

## 5.2 冷却ファンの段を実行中に切り替える(2026-12-18、本拠レビュー v4)

初期値は 1 段目(`params/auxiliary.yaml` の `fan.stage_default` = 1、provisional)。段はエンジンが回っている間も切り替えられる。

```python
from auxsound import fan, load as AL
st = AL.stage_series([(3.0, 2), (8.0, 1)], n=len(w_engine))   # 3 s で 2 段、8 s で 1 段に戻す(1 サンプルに 1 つの値)
src, info = fan.render(w_engine, stage=st)                    # stage は None(= 1)/ 1 / 2 / 配列 / [(時刻 s, 段), ...]
T_aux = AL.crank_torque(rpm, stage=st)                         # エンジン負荷(定常の値をサンプルごと)
```

- 段の値は 1 か 2。2 以外は 1(C API と同じ)。
- 切り替えた瞬間にフランジの比(1:1 ↔ 1:1.5)が変わり、ファンは片側ごとの滑り継手(容量 140 N·m)が滑りながら新しい回転まで運ぶ。2,000 rpm で 1 → 2 段は 0.16 s(2,391 → 3,587 ファン rpm、滑りの仕事 1.4 kJ/片側)、2 → 1 段は 0.11 s(0.96 kJ)。滑っている間は継手の滑り音が出る。
- `crank_torque` は定常のファン動力をサンプルごとに出す。切り替え直後の 0.1〜0.2 s に継手が取る大きいトルク(約 2 × 140 N·m をフランジ側へ)は入れていない(駆動系の `set_fan_stage` も同じ扱い)。
- 段を固定したときの音は前と 1 サンプルも変わらない(新旧のコードで 1 段・2 段とも一致を確かめた。out/ の WAV 25 本も音のデータが同じ)。
- 試聴: `out/fan_stage_switch_2000rpm_exterior_rear.wav`、`_interior.wav`(エンジン 2,000 rpm、3 s で 2 段、8 s で 1 段)。

UE からは、段が変わったときに C API の 2 つを同じ段で呼ぶ(API 5。駆動系スレッドが追加済み): `tanksnd_aux_set_fan_stage(aux, stage)`(ファンの音)と `tanksnd_drivetrain_set_fan_stage(dt, stage)`(エンジン負荷)。どちらも次の process() の頭(ブロックの境目)で切り替わる。初期の段は `tanksnd_aux_create` の fan_stage(1)。

## 6. まだ作っていないもの

- ハッチ・レバー・弾薬ラック: 部品の 3D モデルから FEM でモードを求めてから作ります(設計書 4.2 と同じ方法)。今は仮のモデルも作っていません。
- 砲塔屋根のベンチレーター(電動送風機): 6章の表には無いので作っていません。必要なら発電機と同じ形で足せます。
