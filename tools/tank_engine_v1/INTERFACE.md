# tank_engine_v1 の使い方(エンジン音 v1 の入口)

エンジン音 v1(HL 230 の排気、`sound/engine_sound.py` と UE の `EngineSound/HL230ExhaustModel.*`)を、
履帯・駆動系・伝搬・車内の各フォルダから代用エンジン(`tank_track_sound/engine_start/estart`)の代わりに呼ぶための入口です。
2026-12-17 に Duet のクラウドで作成(本拠の修正依頼 §2)。フォルダの並びは PC の `D:\TankSim` と同じ
(`sound/`、`cad/params/`、`UE/TankSim/Source/TankSim/EngineSound/`)に、`v1entry/` を足したものです。

## 0. 2026-12-17 の 2 回目の修正で出力が変わった点(作り直しが必要)

本拠の判断(`tank_fix_2026-12-17/duet_decisions_2026-12-17.md` の 4-1、4-2)で次の 2 つを変えました。前の出力で作った WAV や npz は作り直してください。

1. **左右**: 気筒 1〜6 は車両の**右**のマフラー(`bank0_side` の既定を `"L"` から `"R"` に)。`exhaust_L` と `exhaust_R` が入れ替わります。
2. **レベル**: 排気管の損失 `wall_loss_scale` を 2.0 → 8.0。片側 1 m で次のように下がります(Leq、2 s):

| 回転 | 無負荷 | 負荷 0.33 | 全負荷 |
|---|---|---|---|
| 800 rpm | 92.9 → 90.2 | 107.3 → 105.7 | 113.9 → 112.6 |
| 1,450 rpm(71.8 Hz の共鳴) | 96.1 → 94.0 | 127.1 → 121.1 | 134.8 → 128.8 |
| 2,000 rpm | 99.2 → 96.8 | 106.1 → 105.0 | 111.6 → 110.5 |
| 2,700 rpm | 105.3 → 102.5 | 106.6 → 104.6 | 113.7 → 112.3 |

共鳴のところ(1,300〜1,600 rpm)で 5〜6 dB、それ以外で 1〜3 dB(無負荷で大きめ)下がります。共鳴の周波数は 72 Hz のままです。
伝搬の 2,000 rpm 無負荷(10 s)は左 99.5 → 96.6、右 99.7 → 96.5 dB、1 点の和 102.7 → 99.6 dB。
車内の砲塔旋回の吹き上がり(最初の 1 s)は 117.7 → 113.9 dB。

## 0a. 2026-12-18(本拠のレビュー v3)で増えたもの

1. **吸気の模型**: `render()` が既定で `res.intake` も作ります(Pa·m、`engine_deck.intake_grille` [-3.500, 0.0, 1.850] から 1 m、キャブレター 4 基の和)。
   位置は `res.positions["intake"]`。代用エンジン(estart)の吸気(どの場面でも約 58.7 dB)の代わりに使ってください。
   排気の標本は吸気の有無で 1 つも変わりません(乱数は吸気専用の種 `intake.seed`)。`render(..., intake=False)` で切れます。
   1 m の値(2.5〜7.5 s): アイドル 800 rpm 45.0 dB、4速 8.4 km/h 75.6 dB、7速 27 km/h 84.4 dB、8速 89.1 dB(排気より 20〜55 dB 小さく、主に 4 kHz より上)。
   方法と根拠は `作業メモ.md` 11 章。
2. **トルクの平滑化**: `load_from_torque(rpm, T)` はトルクを先に 10 Hz の零位相低域通過に通します(`smooth_hz=10.0`、`None` で前と同じ)。
   駆動系の T_eng に残る気筒のトルク脈動で負荷が 1 サイクルの中で 0〜1 を往復し、排気 1 m が計算ごとに最大 11 dB 変わっていたため(作業メモ 10 章)。
3. **npz**: `to_propagation_npz(res, path)` の `intake` は v1 の吸気になり、`intake_is_v1` が True、`intake_pos` が入ります。

## 0b. 2026-12-22 気筒の間隔 165 → 141 mm(作り直しが必要)

D 655/31c の縦断面図からの測定で `exhaust.cylinder_pitch` を 0.165 → 0.141 m、`intake.plenum_length` を 0.30 → 0.28 m にしました。
1 m の値(15 条件)は全体で −3.3〜+1.5 dB、A 特性で −0.4〜+0.9 dB、1/3 オクターブごとには最大 8.5 dB 変わります(`docs/duet_review_v4_2026-12-22.md` 3章 4)。
トルクと負荷の表は変わりません。前の出力で作った WAV や npz は作り直してください。

## 1. 呼び方(Python)

```python
import sys; sys.path.insert(0, "/mnt/project-files/tank_engine_v1")   # PC では D:\TankSim\tools\tank_engine_v1 など置いた場所
from v1entry import engine as V1

res = V1.render(rpm, load)            # rpm, load: 1 サンプルごとの配列(48 kHz)。スカラーも可
res.exhaust_L, res.exhaust_R          # 左右のマフラー出口から 1 m の音圧(Pa、= Pa·m)、モノラル、rpm と同じ長さ
res.fire_time, res.fire_cyl           # 点火通知の時刻(s、最初の出力サンプルから)と気筒(1〜12)
res.fire_sample                       # 同じくサンプル番号
res.positions["exhaust_L"]            # 出口の位置(共通の車両座標、m)= tank_common の engine_deck.exhaust_outlets
res.p1m                               # 左右を 1 点で足したもの(engine_sound.render の p1m、UE が鳴らすもの)
res.intake                            # 吸気口(engine_deck.intake_grille)から 1 m の音圧(Pa·m)。2026-12-18 から
res.positions["intake"]               # 吸気口の位置(共通の車両座標、m)

y = V1.render_intake(rpm, load)       # 吸気だけ(probe=True で絞り弁の面積 m² とマニホールド圧 Pa も返す)
```

| 引数 | 意味 |
|---|---|
| `rpm` | エンジン回転数(rpm)。300 未満は模型の表の下端で扱う(始動・停止の模型は無い)。0 でクランクが止まる |
| `load` | 0 = 無負荷(アイドル・空ぶかし・クラッチを切った間)〜 1 = 全開。吸気弁閉の圧力を無負荷の値と全開の値の間で直線に動かす |
| `preroll` | 最初の出力の前に `rpm[0]`、`load[0]` のまま回す時間(既定 0.6 s、管を満たすため。engine_sound と同じ) |
| `backend` | `"cpp"`(既定。g++ か clang++ があれば)/ `"python"`(基準の実装、約 50 倍遅い)。どちらも同じサンプルを出す |
| `seed` | サイクルごとのばらつきの乱数の種(既定は engine_sound.yaml の variation.seed) |
| `bank0_side` | 気筒 1〜6 がつながるマフラー。既定 `"R"`(車両の右。本拠の判断 4-2、D 655/31c p.62)。`"L"` で逆にできる |
| `fs` | 48000 のみ(模型の標本化周波数) |
| `overrides` | yaml の値をその呼び出しだけ置き換える辞書。例 `{"gas.wall_loss_scale": 4.0}`、`{"intake.hiss_lighthill_k": 0.0}`。無い名前は KeyError。C++ も同じ値でビルドされる |
| `intake` | 吸気の模型も回すか(既定 True)。False なら `res.intake` は None |

トルクから負荷へ: `load = V1.load_from_torque(rpm, T)`(T はクランクの正味トルク N·m)。v1 と同じサイクル・摩擦・無負荷の吸気圧で
`torque_at(rpm, load)` を作り、その逆を取る。負のトルクは 0、全開を超えると 1(`report=True` で何割が頭打ちかを返す)。
トルクは先に 10 Hz の零位相低域通過に通す(`smooth_hz`、既定 10.0。`None` で通さない)。T_eng の生の列をそのまま渡してよい。
全開トルクは 2,500 rpm で 1,683 N·m(599 PS)、3,000 rpm で 1,638 N·m(700 PS)。

## 2. 伝搬のフォルダへ(tank_propagation_sound)

`tprop/sources.py` の `engine_from_outlets(exhaust_L, exhaust_R, intake, valvetrain=None)` と同じ形(Pa·m、48 kHz)。
ファイルで渡すなら:

```
python3 /mnt/project-files/tank_engine_v1/v1entry/engine.py --rpm 2000 --load 0 --seconds 33 --npz v1_outlets.npz
python3 scripts/make_wavs.py --engine-npz v1_outlets.npz          # 伝搬のフォルダで
```

npz のキー: `exhaust_L`、`exhaust_R`、`intake`(Pa·m。2026-12-18 から v1 の吸気)、`rpm`、`fs`、参考に `fire_time`、`fire_cyl`、
`intake_is_v1`(True)、`intake_pos`。`V1.to_propagation_npz(res, path, intake=代用の吸気)` で吸気だけ別のものを入れることもできる(そのとき `intake_is_v1` は False)。

`tprop/sources.py` の `engine_v1()` は今は吸気を代用エンジンから取っています(伝搬のスレッドのファイルなので書き換えていません)。
v1 の吸気にするには、`engine_from_outlets(res.exhaust_L[:n], res.exhaust_R[:n], res.intake[:n])` とし、弁の打音(valvetrain)だけ代用のものを残します。
2026-12-17 に `engine_npz()` で読めることを確かめた(33 s、C++ で約 5 s)。

## 3. 他のフォルダでの置き換え方

| フォルダ | 今の代用 | v1 での置き換え | v1 に無いもの(代用のまま残す) |
|---|---|---|---|
| 伝搬 | `sources.engine()`(絞り 0.029、約 2,000 rpm) | 2 章。`render(np.full(n, 2000.0), 0.0)`。吸気は `res.intake` | 弁の打音 |
| 車内 | `isound/sources.py` の `engine(tr)`: `exhaust_standin` を左右に 0.5 倍ずつ、吸気は estart | `rpm = tr["w0"]·60/2π`、`load = load_from_torque(rpm, T)`、左右は `exhaust_L` / `exhaust_R` をそのまま、吸気は `res.intake`(位置 `res.positions["intake"]`) | 取付の力(T_eng から)、ブロックの放射(estart の p_cyl から) |
| 駆動系 | `dtsound/chain.py` の代用トルク | 排気音は chain の rpm と T_eng から `render(rpm, load_from_torque(rpm, T_eng))`。全開トルク曲線を v1 に合わせたいときは `torque_at(rpm, 1.0)` | クランクのトルクの脈動(v1 は出さない) |
| 履帯 | `engine_start`(始動〜アイドル、吸気) | エンジンが回ってから(300 rpm 以上)の排気と吸気を v1 に | 始動(慣性始動機・セル)の間の吸気 |

位置は必ず `res.positions`(共通座標)を使ってください。旧座標(左履帯中心 Y = 0)のフォルダは `Y − 1.411` で旧座標に戻せます。

## 4. 左右の出口と 1 点の和の違い(注意)

左右のバンクは 60° ずれて点火するので、各バンクの 3 次(点火周波数の半分)は左右で逆位相です。
両出口から等距離の点(真後ろ)では打ち消し、横では打ち消しません。例(1 m):

| 条件 | 左 | 右 | 1 点で和 |
|---|---|---|---|
| 800 rpm 無負荷 | 91.7 dB | 90.9 dB | 95.6 dB |
| 2,000 rpm 負荷 0.5 | 107.2 dB | 107.3 dB | 100.9 dB |
| 回転上昇 800→2,500 rpm 負荷 0.4 のピーク | 40.6 Pa | 39.7 Pa | 10.9 Pa |

(2026-12-17 の 2 回目の修正の後。左右は気筒 1〜6 = 右で数えている。)

伝搬のように出口を 2 点に置く使い方では左右を別々に渡してください(`p1m` を 2 点に半分ずつ置くと、横で弱く出ます)。
UE の `HL230EngineSoundComponent` は今は 1 点の和を鳴らしています(変更はしていません)。

## 5. 確認

`python3 v1entry/check.py`(結果は `sound/out/check_v1entry.txt`): C++ と Python が回転数と負荷を毎サンプル変えても 1e-12 以内で一致、
定常で engine_sound.render と一致、回転上昇で cpp_check と一致、トルクの逆変換(4b: 脈動のあるトルクの平滑化)、点火の数(1,500 rpm で 150 回/s)、
6: 吸気の C++ と Python の一致(最大差 1.8e-15 Pa)、マニホールドの平均圧が v1 の吸気弁閉の圧力と 2 % 以内、排気が吸気の有無で全標本一致。

## 6. 中身

| ファイル | 内容 |
|---|---|
| `v1entry/engine.py` | 入口(`render`、`load_from_torque`、`torque_at`、`to_propagation_npz`、コマンドライン) |
| `v1entry/hl230_capi.cpp` | C の入口(`hl230_render`、`hl230_intake_render`)。UE と同じ `HL230ExhaustModel.cpp`、`HL230IntakeModel.cpp` を包むだけ |
| `sound/intake_sound.py` | 吸気の模型(Python の基準の実装)。値は `engine_sound.yaml` の `intake:` |
| `UE/.../EngineSound/HL230IntakeModel.h/.cpp` | 吸気の模型の C++(Python と標本ごとに一致)。`DefaultIntakeParams()` は `HL230SoundParams.cpp` |
| `v1entry/check.py` | 上の確認 |
| `v1entry/runup_compare.py` | 排気管の損失を変えた吹き上がりの比較(`sound/out/wall_loss_runup/`、作業メモ 9 章) |
| `sound/`、`cad/params/`、`UE/.../EngineSound/` | v1 本体(PC からの写し。2026-12-17 の変更は `作業メモ.md`) |

排気管の損失(72 Hz の共鳴の鋭さ)は `cad/params/engine_sound.yaml` の `gas.wall_loss_scale` の 1 つの値で決まる(現在 8.0、暫定)。
Python と C++ の入口は次の呼び出しから新しい値を使う。UE は `python3 sound/gen_ue_params.py` で `HL230SoundParams.cpp` を作り直してビルドする。
yaml を変えずに試すときは `render(..., overrides={"gas.wall_loss_scale": v})` か、コマンドラインの `--wall-loss v`。

C++ の共有ライブラリは初回に一時フォルダ(`HL230_BUILD` で変えられる)へビルドします。パラメータはその時の yaml から作るので、
yaml を変えても Python と C++ はずれません(UE 用の `HL230SoundParams.cpp` は従来どおり `sound/gen_ue_params.py` で作り直す)。
必要なもの: Python 3、numpy、PyYAML、(C++ を使うなら)g++ か clang++。

## 7. UE で吸気を鳴らすには(まだつないでいません)

`HL230IntakeModel.h` の `HL230Sound::FIntakeModel` は単体で使えます。排気と同じ回転・負荷・追加角を毎標本渡します。

```cpp
#include "HL230IntakeModel.h"
HL230Sound::FIntakeModel Intake(HL230Sound::DefaultParams(), HL230Sound::DefaultIntakeParams());
// 毎標本(排気の M.ProcessSample(Extra) と同じ場所で)
Intake.Rpm = M.Rpm;  Intake.Load = M.Load;
const double IntakeP1m = Intake.ProcessSample(Extra);   // 吸気口から 1 m の音圧(Pa)
```

構築は確保をするので音のスレッドの外で。`ProcessSample` は確保しません。吸気口は排気と別の位置(engine_deck.intake_grille)なので、
別の音源(別の USoundWave / 別の減衰)にするのが望ましいです。`HL230EngineSoundComponent` の変更は本拠でお願いします。
値を変えたら `python3 sound/gen_ue_params.py` で `HL230SoundParams.cpp` を作り直します(2026-12-18 に作り直し済み。排気の値は前と同じ)。
