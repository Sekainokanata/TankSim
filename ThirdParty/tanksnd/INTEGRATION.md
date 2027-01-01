# tanksnd: 戦車の音の C++ ライブラリと UE への組み込み手順

クラウドで作成(2026-12-16)。Python の試作(tank_track_sound、tank_drivetrain_sound、tank_aux_sound)を
C++17 に移したもの。UE にも外部ライブラリにも依存しない。GitHub には push していない。
2026-12-17(本拠のレビュー v2 の T6)で伝搬・車体の前計算・車内音・武装を足した。C の窓口の版は 19(`TANKSND_API_VERSION`、2026-12-30。車両 1 両をまとめて鳴らすなら §13 だけ読めばよい)。

## 1. 中身

| 部分 | C++ のクラス | C の窓口 | 音源の数 |
|---|---|---|---|
| 履帯と足回り(片側ずつ) | `TrackSide` | `tanksnd_track_*` | 出力 36(普段鳴るのは 33、まとめるモードで 22) |
| 吸気・絞りのヒス・始動機 | `IntakeStartSound` | `tanksnd_intake_*` | 8(うち 2 つは代用の排気と動弁) |
| 代用エンジン(試験用) | `EngineStandin` | `tanksnd_engine_standin_*` | − |
| 駆動系(クラッチ、変速機、操向、ブレーキ、最終減速) | `DrivetrainSim` + `DrivetrainSound` | `tanksnd_drivetrain_*` | 12(2026-12-17 に操向の継手 左右 `coupling_L/R` を追加) |
| 補機(冷却ファン 4 基、砲塔旋回、発電機、排煙ファン) | `AuxSound` | `tanksnd_aux_*` | 15(2026-12-17 に砲塔リング `TurretRing`、2026-12-18 に排煙ファンの入口と出口を追加、§12) |
| 屋外の伝搬(1 音源 → 1 聞き手) | `PropagationPath` | `tanksnd_prop_*` | 音源ごとに 1 つ(§8) |
| 車体の指向性(BEM 表、25〜250 Hz) | `HullDirectivity` | `tanksnd_hull_*` | 伝搬に差し込む(§9) |
| 車内音(乗員の耳、L/R) | `InteriorBank` + `InteriorListener` | `tanksnd_interior_*` | 乗員 1 人に 1 つ(§10) |
| 武装(主砲の爆風・前駆波・弾の衝撃波・後座) | `weap::Weapons` | `tanksnd_weapons_*` | 聞き手ごとに 1 つ(§11) |

- 48 kHz、256 標本のブロック。音源の部分(履帯、吸気、駆動系、補機)の出力は「音源から 1 m での音圧 [Pa·m]」の mono float。
- 音源の部分には距離減衰、空気吸収、地面、ドップラー、遮蔽が入っていない。屋外は伝搬(§8)、車内は車内音(§10)に通す。
  武装(§11)は聞き手の位置での音圧 [Pa] を直接出す(爆風は非線形なので距離ごとに形が変わる)。
- `*_process` は処理中にメモリを確保しない(試験で確認)。`*_create` は確保するので音の処理の外で呼ぶ。
- パラメータは `data/*.json`(Python の yaml から `tools/bake_*.py` で作った生成物)。yaml が正。

ファイル:
```
include/tanksnd/tanksnd_c.h   C の窓口(UE からはこれだけ使えばよい)
include/tanksnd/*.hpp, src/*.cpp   本体
data/*.json                   パラメータ(実行時に読む、合計 約 1.5 MB)
data/interior/                車内の伝達関数(PC で焼く、乗員 1 人・状態 1 つで 52 MB、§10)
apps/render_offline.cpp       Python と同じ場面の WAV を作る試験用プログラム
tests/, tools/                試験(Python との比較)
```

## 2. Windows でライブラリを作る

UE の警告の規則に巻き込まれないように、UE の外で静的ライブラリにしてからリンクするのを勧める。

1. このフォルダを `D:\TankSim\ThirdParty\tanksnd\` に置く(リポジトリの並び。2026-12-22 に確定。tests/ref と tools は無くても作れる)。
2. 「x64 Native Tools Command Prompt for VS 2022」で:
   ```
   cd D:\TankSim\ThirdParty\tanksnd
   cmake -S . -B build -G "Visual Studio 17 2022" -A x64
   cmake --build build --config Release
   build\Release\test_core.exe
   build\Release\test_c_api.exe
   build\Release\test_prop.exe
   build\Release\test_hull.exe
   build\Release\test_interior.exe
   build\Release\test_weapons.exe
   ```
   この 4 つは Python 無しで動く(参照は `tests/ref/` に同梱)。それぞれ「… 0 failed」になればよい。
   `test_c_api` が「29 passed, 0 failed」になれば、窓口・メモリ確保なし・C++ との一致が確認できる。
   Python 比較の試験(`ctest -C Release`)は Python と numpy、scipy、numba が必要で、PC では省いてよい。
   MSVC の版は UE をビルドする版にそろえる。新しい 14.51 で作ると、14.50 の UE とのリンクで止まる。
   そのときは最初の行に `-T version=14.50` を足す(2026-12-31、Main-PC で確認)。
3. 必ず Release(または RelWithDebInfo)で作る。UE の Development Editor は /MD の実行時ライブラリを使うので、
   Debug(/MDd)のライブラリはリンクできない。

## 3. UE のプラグインにつなぐ

1. プラグイン(例 `Plugins/TankSound`)のモジュールの `Build.cs` に:
   ```csharp
   string Lib = Path.Combine(PluginDirectory, "../../ThirdParty/tanksnd");   // D:\TankSim\ThirdParty\tanksnd
   PublicIncludePaths.Add(Path.Combine(Lib, "include"));
   PublicAdditionalLibraries.Add(Path.Combine(Lib, "build/Release/tanksnd.lib"));
   ```
2. `data/` を `Content/Sound/tanksnd/`(またはプラグインの Resources)にコピーし、パッケージ時に入るように
   「Additional Non-Asset Directories to Package」に加える。起動時に
   `tanksnd_data_load(TCHAR_TO_UTF8(*FPaths::ProjectContentDir() / TEXT("Sound/tanksnd")), err, 256)`。
3. 音を出す口: `ISoundGenerator`(UE5)か `USynthComponent::OnGenerateAudio` の中でブロックごとに
   `*_process` を呼ぶ。UE の音声の 1 回の要求は 256 とは限らない(既定 1024 など)ので、
   256 標本ずつ作って溜める小さなリングバッファを挟む。サンプルレートが 48 kHz でない設定では動かさない
   (または 48 kHz で作ってから変換する)。
4. 音源の置き場所: `*_source_position` が車体座標(x 前、y 左、z 上、m)を返す。UE は cm で y が右なので
   `(x*100, -y*100, z*100)`。全部の音源を別々の音として置くと 1 両で約 100 になるので、最初は
   - 自車: 履帯は `tanksnd_track_set_grouped(1)` にしたうえで、片側を起動輪・誘導輪・転輪の前中後・車体の数個に足し合わせ、駆動系は車体中央 1 つに、
     補機はファン(後部)・砲塔・発電機の 3 つに足し合わせて置く、
   - 他車: さらに 1〜2 個にまとめる、
   程度から始めるのがよい。大きさは 1 m 基準の Pa·m なので、UE のゲインは「1 Pa = 94 dB」を目安に
   全体で一度合わせる(Python の試聴ファイルは 8 m で割ってあるので、Python の値 × 8 = ライブラリの値)。

## 4. 各部分の入力と、エンジン音 v1 側で合わせること

v1(PC の D:\TankSim、コミット ad936a4)の中身はクラウドから見えないので、ここはつなぐ側で確認が要る。

### 履帯
- 入力: 片側ごとの履帯の速度 [m/s](車体に対する速度、毎標本)、転輪 8 か所の路面の高さ(段差、無くてもよい)、
  地面の種類 `tanksnd_track_set_ground`。
- 出力は速度の入力より 128 標本(2.7 ms)遅れる。映像との同期で問題になる量ではない。
- 車両の物理ができたら、起動輪の回転から履帯速度を出して渡す。それまでは操作の速度をそのまま渡す。

### 吸気と始動
- `tanksnd_engine_frame` に毎標本: 回転数、絞り開度、始動機の回転とトルク、始動機クラッチの滑り、
  始動機の指令、キャブレター 4 基それぞれの空気流量 [kg/s] とその後ろのマニホールド圧 [Pa]、
  吸気弁が閉じる瞬間(気筒番号 1〜12 と着火したか)。
- v1 に必要な追加:
  1. 始動機のトルクを v1 のクランクの式 J dω/dt に足す(`StarterModel`、電動と慣性の 2 種類)。
  2. 4 基のキャブレターの流量とマニホールド圧を毎標本出す。v1 に無ければ、当面は
     `tanksnd_engine_standin_*` の代用エンジンの値で鳴らせる(回転数は v1 と別に動くので、試聴用)。
  3. 代用の排気と動弁の音(`ExhaustStandin`、`ValvetrainStandin`)は v1 の音があれば使わない。
  4. 2026-12-18 から v1 に吸気の模型がある(UE の `HL230IntakeModel`、C の `hl230_intake_render`、tank_engine_v1/INTERFACE.md の 2・3 章)。
     v1 の吸気を使うときは、ここの吸気の音源(`carb1`〜`carb4`、`hiss`)は鳴らさず、始動機(`starter`)だけ使う。
     v1 の吸気は 1 m の音圧 Pa·m なので、そのまま伝搬(§8)の音源として `engine_deck.intake_grille` [−3.500, 0, 1.850] に置き、
     車内(§10)には rep `intake`(`tanksnd_interior_rep_for_source(bank, "intake")`)に入れる。C++ 側に変更は要らない(どちらも任意の信号を受ける)。
- 空ぶかしの後に代用エンジンの回転が 201〜290 rpm まで落ちていた件は、2026-12-17 にアイドル保持の積分の巻き込み止めと
  比例ゲイン 0.004 → 0.02 で直した(Python と C++ の両方、最低 732 rpm。`作業メモ_2026-12-17_cpp.md` §3・§8)。

### 駆動系
- 入力: ブロックごとにアクセル、クラッチペダル、左右ブレーキ、操向(大小の半径、左右)、変速の要求。
- 軸系の 0 番目(エンジン + プロペラ軸の前半)は今も代用のクランクだが、全開トルクは v1 のトルク表
  (`data/drivetrain.json` の `v1_torque`、tank_engine_v1 から生成)を使う。v1 には今はクランクの運動の式が無く、
  UE の HL230 部品は回転数と負荷 0〜1 で鳴る。そこで(2026-12-17、Python の車内音と同じつなぎ方):
  1. v1 の Rpm = `tanksnd_drivetrain_engine_omega` × 60 / 2π
  2. v1 の Load = `tanksnd_drivetrain_v1_load`(エンジントルクを 10 Hz でならし、v1 のトルク表を逆に引いた値)。
     2026-12-18: ならしは 10 Hz の 1 極を 4 つ直列(遅れ約 64 ms)。v1 の load_from_torque(前後に 2 回、位相 0)と平均で 0.0024 以内
     (ctest `v1_load_vs_python`)。エンジントルクはエンジンが出すトルクで、補機(冷却ファン 4 基と発電機)の分も含む(4速 8.4 km/h で約 0.196、7速 27 km/h で約 0.502)。
  v1 がクランクの式を持ったら、0 番目の自由度を v1 に置き換え、v1 にはプロペラ軸のトルク
  (`tanksnd_drivetrain_propshaft_torque`、記録の R_T_PS)を負荷として返す。
- `tanksnd_drivetrain_engine_omega` が毎標本のエンジン角速度、`vehicle_speed` が車速、`yaw_rate` が旋回速度。
  補機と履帯の入力にそのまま使える。
- 変速の手順のイベント(レバー、弁、ドグ、シンクロなど)は `tanksnd_drivetrain_event` で取れる
  (画面の表示や振動に使える)。
- 2026-12-18(API 5、本拠レビュー v4 の 4): 冷却ファンの段を走行中に替えられる。`tanksnd_drivetrain_set_fan_stage(t, 1|2)` で
  補機のクランクトルク(ファン 4 基の分)の係数が段 1 の 0.000831 から段 2 の 0.002806 N·m·s²(2027-01-01 に風量を走りの計算にそろえた。前は 0.001026 と 0.003463)(1.5³ = 3.375 倍)になる。
  初期値は段 1(`drivetrain.yaml` aux_load.fan_stage を焼いた値)。どのスレッドから呼んでもよく、次の `tanksnd_drivetrain_process` の頭で効く。
  今の段は `tanksnd_drivetrain_fan_stage`。**補機の `tanksnd_aux_set_fan_stage` にも同じ段を渡す**(音と負荷が別々の部品なので)。
- 2027-01-01(API 20): 冷却ファンのクラッチ。`tanksnd_drivetrain_set_fans(t, 0|1)` で切る・つなぐ(初期値 1)。どのスレッドからでもよく、次の process の頭で効く。
  切ると補機のクランクトルクのファンの分がレバーの動く 0.35 s で抜け、つなぐとファンが回転に追いつくまで滑りクラッチの伝えるトルクが掛かる。
  今のファンの速さは `tanksnd_drivetrain_fan_speed`(rad/s)、クランクが受けるトルクは `tanksnd_drivetrain_fan_load`。
  部品を別々に使うときは、補機の `fan_clutch`(毎標本)にも同じ 0/1 を渡す。車両まるごと(`tanksnd_vehicle_*`)なら `tanksnd_vehicle_set_fans` の 1 回で両方に届く。

### 補機
- 入力: エンジン角速度 [rad/s](毎標本、必須)、左右のファンのクラッチ(0〜1、無ければつながった状態)、
  ファンの段 1/2(`tanksnd_aux_set_fan_stage`、2026-12-18 から走行中も可。下の API 5)、砲手のペダル −1〜1(0.05 秒の一次遅れでならしてから渡す)、
  手動旋回の切り替え、手回しハンドルの角度、砲塔のロックピンの出し入れ(ブロック内の標本番号と種類)。
- `parts` でファン・旋回・発電機を個別に切れる(遠い戦車ではファンだけ、など)。
- 2026-12-18(API 4): 砲塔の排煙ファン(`TANKSND_AUX_SMOKE_FAN`、音源 `smoke_fan_inlet` / `smoke_fan_outlet`)。入力は
  `smoke_fan`(スイッチ 0/1、毎標本)と `turret_azimuth`(砲塔の向き [rad]、+ が左。音源の位置を回す)。`tanksnd_aux_input` は `{0}` で初期化する
  (古い呼び出しは切れた状態・0° になる)。止まって 400 ブロック(約 2 s)たつと計算しない。計算量は鳴っている間 1.8 %。
- 2026-12-18(API 5、本拠レビュー v4 の 4): `tanksnd_aux_set_fan_stage(a, 1|2)` は走行中に呼んでよい(以前はエンジンを止めてから)。
  どのスレッドからでもよく、次の `tanksnd_aux_process` の頭で段が替わる。そのブロックの境でフランジの比が 1 ↔ 1.5 に一度に変わり、
  左右のすべりクラッチが滑ってファンを新しい速さへ運ぶ(2500 rpm で 1 → 2 は約 0.3 s、2 → 1 は約 0.17 s。滑っている間はクラッチのすべりの音)。
  初期値は `tanksnd_aux_create` の fan_stage(1 を渡す)。今の段は `tanksnd_aux_fan_stage`。駆動系の `tanksnd_drivetrain_set_fan_stage` にも同じ段を渡す。
  UE からは、例えば部品のプロパティ「ファンの段」が変わったら両方を呼ぶ。

## 5. 計算量(Xeon 2.3 GHz の 1 コア、実時間に対する割合、戦車 1 両)

| 部分 | 細かい | 履帯をまとめた場合 |
|---|---|---|
| 履帯 左右 | 14.8 % | 9.3 % |
| 代用エンジン + 吸気 | 5.6 % | 6.1 % |
| 駆動系 | 16.8 % → 2026-12-17 版 約 21 % | 18.6 % |
| 補機 | 12.4 % | 13.5 % |
| 合計 | 約 50 % | 約 48 % |

(右の列は測り直しの揺れを含む。デスクトップの CPU なら概ねこの半分。)
2026-12-18: 補機に排煙ファン(鳴っている間 +1.8 %)、駆動系に補機の負荷(差は測れないほど小さい)。車内音は §10 の 8。
自車 1 両なら音声スレッド 1 本で足りるが、何両も同時に鳴らすには間引きが要る。下げられる所:
駆動系の変速機箱 240 モード × 入力 9〜12 点(AVX で 4 列、弱いモードを省く)、ファン 4 基の
29 帯域の雑音(遠い戦車では 1 基分を 4 か所に使い回す)、履帯のまとめ。

## 6. 試験

- `test_core`: 共通部品を Python と標本単位で比較(21 件)。
- `test_c_api`: C の窓口で全部を動かし、C++ のクラスと 1 ビットも違わないこと、`*_process` でメモリ確保 0 回を確認。
- `track_vs_python` / `estart_vs_python` / `drivetrain_vs_python` / `aux_vs_python`: Python の参照の音
  (`tests/ref/`)と音源ごとの RMS と 1/3 オクターブ帯、軸系や機構の波形、イベントを比較。乱数の並びが
  numpy と違うので、雑音を含む音は統計で比べる。許容幅の決め方は `作業メモ_2026-12-16_cpp.md`。
- 2026-12-16 時点で 6 件すべて合格。2026-12-17 に Python の修正(Kv ≤ 1.5、遊星を 1 個ずつ、最終減速機の側板、
  v1 のトルク、9 場面)に合わせて参照を作り直し、6 件すべて合格。Kv の制限だけは C++ が因果的な近似なので、
  制限が効く場面の最終減速機は波形ではなく RMS と帯域で比べる(`作業メモ_2026-12-17_cpp.md` §2)。
- 2026-12-17 v2: 剛性変動の力の係数(stiffness_force_scale 0.12、案 a)は `tools/bake_drivetrain.py` が TE の `var` に掛けて焼く。参照を作り直し 6 件すべて合格(`作業メモ_2026-12-17_cpp.md` §9)。
- 2026-12-18 v3: 補機の負荷、武装の小数遅延、排煙ファン、車内の乗員の切り替え・別スレッド・無音の飛ばしに合わせて参照を作り直し、
  v1 の負荷の照合 `v1_load_vs_python` を足した。ctest 11 件すべて合格(`作業メモ_2026-12-17_cpp.md` §11)。
- 2026-12-18 v4: ファンの段の切り替えの照合 `fan_stage_switch`(tools/check_fan_stage.py)を足した。ctest 12 件すべて合格(`作業メモ_2026-12-17_cpp.md` §12)。
- 2026-12-18 MSVC の指摘: 04_brake は止まった後の歯のすき間の当たりが浮動小数点の差に敏感なので、外れたトレースは統計(外れたサンプル 1 % 以下、実効値と平均 1e-5 以下)で見る。MSVC は `/utf-8`。補機の場面 `fan_stage_switch_2000rpm` を焼き物と照合に足した(`作業メモ_2026-12-17_cpp.md` §13)。
- 2026-12-17 T6: `test_prop`(伝搬 6 場面、22 件)、`test_hull`(BEM 表の引き方 400 点、4 件)、`test_interior`(車内 4 場面、14 件)、
  `test_weapons`(武装 12 場面、20 件)を追加。どれも Python 版(`tools/ref_*.py` が作る参照)と同じ入力で比べ、
  レベルの差はどれも 0.001 dB 未満(求められた 0.1 dB に十分収まる)。音の処理の呼び出しでメモリ確保 0 回。
  ctest 10 件すべて合格(クラウド、g++ 13、Release)。

## 7. 移していないもの

- 武装のうち、砲の機構(閉鎖機、薬莢、モードの固まり)、装甲への着弾、MG34 の機構、砲口の噴流の雑音、車内の混ぜ合わせ
  (tank_weapon_sound の gunmech・armor・mg34・muzzle_jet・render の車内部分)。当面は武装スレッドが焼いた
  `out/interior_sources/` の WAV(`interior_sources.json` が音源の名前と位置を持つ)を一発ものとして鳴らし、車内では
  §10 の車内音に通す(焼いた車内の伝達関数にはこの音源も入っている)。
- 照準の仰角を求める `shock.aim_elevation`(ゲームでは砲の実際の向きを渡すので要らない)。
- 屋外の試聴用の周りの音(`render.outdoor_env`)と左右の耳(頭の影)。UE では Steam Audio の HRTF に任せる。

## 8. 伝搬を UE につなぐ(`tanksnd_prop_*`)

Python の tprop.render(頭の中心、ears=False)を流れ処理にしたもの。1 つの音源から 1 人の聞き手まで:
遅れ時間とドップラー、1/R、ISO 9613-1 の空気吸収、地面の反射(球面波の Q、Miki のインピーダンス)、
車体と砲塔の箱による遮蔽、薄い地形の壁、音源の指向性(管、ピストン、無指向)。

1. 起動時に `tanksnd_data_load`(`propagation.json` があれば使える)。音源ごとに
   `tanksnd_prop_create(d, pos, kind, max_delay_s)`。pos は `*_source_position` の値(車体座標)、kind は
   `TANKSND_PROP_EXHAUST`(排気管)、`TANKSND_PROP_GRILLE`(ファンの格子)、その他は `TANKSND_PROP_OMNI`。
   max_delay_s は残す最長の遅れ(1 km なら 3 s)。作るときにメモリを確保するので音の処理の外で。
2. 座標の変換(UE は左手系、cm): `x = X/100`、`y = -Y/100`、`z = Z/100`、車体の向き `yaw = -Yaw × π/180`。
   pose = (車体の原点の x, y, yaw)、listener = 聞き手の頭の中心 (x, y, z)。車体の原点は
   `tank_common/vehicle_frame.yaml` の原点(車体中心線、地面の高さ)。
3. 最初に `tanksnd_prop_reset(p, pose, listener)`。その後ブロックごとに
   `tanksnd_prop_process(p, dry, n, pose_end, listener_end, out)`。dry は音源の部分の出力(Pa·m)、
   pose と listener はそのブロックの終わりの値。out は聞き手の位置の音圧 [Pa]。n は 4096 以下なら何でもよい。
4. 環境(気温、湿度、気圧、地面の種類、遮蔽と反射の入り切り、壁 8 枚まで)は `tanksnd_prop_set_env`。
   音声のスレッドで process が走っている間に別のスレッドから呼ばない。次の枠から効く。
5. 遅れ: 音響の遅れ(距離/音速)のほかに `tanksnd_prop_latency()` = 1408 標本(29.3 ms)遅れる。
   これに音源の部分の遅れ(履帯 128 標本など)が足される。映像と合わせたいときはこの分だけ見た目を遅らせるか、
   許容する(30 ms 前後は気になりにくい)。
6. Steam Audio との分担: 出力を Steam Audio の音源(mono)に渡し、その音源では
   **距離減衰、空気吸収、ドップラー(UE のピッチの変化も)を切る**(どれもこの中に入っている)。
   方向(HRTF)と、必要なら建物の反射・残響は Steam Audio に任せる。地形の遮蔽は二重にならないよう、
   薄い壁をこちらに渡すか Steam Audio の遮蔽を使うかのどちらか一方にする。
7. 音源の指向性の向きは車体の向き(yaw)で回す(2026-12-17、Python の試作は回していなかった。作業メモ §10)。
8. 計算量: 1 経路あたり実時間の約 1.3 %(クラウドの Xeon 2.3 GHz、1 コア、車体の表あり・なしとも)。音源が多いときは、近いものは細かく、遠い戦車は 1〜2 本にまとめる(§3 の 4)。

9. 坂と丘(API 17、2026-12-30): `tanksnd_prop_set_terrain(p, 高さの列, 点の数)`。音源の側から聞き手まで、両端を含めて等間隔の地面の高さ(m、基準は何でもよい)。
   渡さなければ平地のままで、1 標本も違わない。車両をまとめて鳴らすときは §13 の `tanksnd_vehicle_set_terrain`。

## 9. 車体の指向性(`tanksnd_hull_*`、tank_hull_model の BEM 表)

- `data/hull.json`(`tools/bake_hull.py`)。排気、吸気、ファン、起動輪、砲口など、車体の 3D モデルで BEM を解いた
  音源ごとに、25〜250 Hz の 1/3 オクターブ帯の「戦車あり / 地面だけ」の比(方位 36 × 仰角 9 × 砲塔の角度 4)。
- 伝搬に差し込む: `tanksnd_prop_set_hull(p, d, tanksnd_hull_source_index(d, "exhaust_L"), 0, 0)`。
  250 Hz 以下は BEM の表が箱の遮蔽の代わりになり、500 Hz 以上は箱の遮蔽、その間は混ぜる(250 / 500 Hz は
  私の推定、本拠で決めてほしい)。砲塔の角度は `tanksnd_prop_set_turret`(車体に対して、90 = 左)。
- 表の引き方(方位・仰角は双一次、砲塔は周期の線形、足りない 90°/270° は計算済みの帯から補う、160〜250 Hz は砲塔 0° のみ)は
  `tools/hull_lookup.py` に書いた(tank_hull_model の bem/README 3 の言葉を手順にしたもの)。

## 10. 車内音(`tanksnd_interior_*`)

tank_interior_sound の伝達関数(`isound.render._H(Interior(状態), 音源, 耳)`)を 65536 点のインパルス応答にして畳み込む。
Python の試聴と同じ式で、差は 0.0004 dB 以内。

1. **PC で焼く**(大きいのでクラウドの data/ には入れていない):
   ```
   cd D:\TankSim\ThirdParty\tanksnd
   python tools/bake_interior.py                         (乗員 5 人 × 状態 3 つ、約 80 秒 + 書き出し)
   python tools/bake_interior.py --crew driver --states closed open
   ```
   tank_interior_sound と tank_weapon_sound(`out/interior_sources/interior_sources.json`)と tank_common を
   同じフォルダの下に置き、そのフォルダを環境変数 `TANKSND_PY_ROOT` で渡す(例 `set TANKSND_PY_ROOT=D:\TankSim\tools`)。
   `tools/` の他の bake_*.py・ref_*.py も同じ変数を読む(無ければ `tools/pyroot.py` がリポジトリの `tools/`、次に隣のフォルダを探す)。`data/interior/` に `index.json` と `ir_<乗員>_<状態>.f32`、`headset.f32` ができる。
   状態は closed(全部閉)、commander_open(車長のハッチ)、open(4 つとも)。
2. 起動時: `tanksnd_interior_bank_load(dir, "driver", states, n, err, len)`(states を NULL にすると全部)。
   聞き手 1 人に `tanksnd_interior_create(bank, state)`。
3. ブロックごと: 鳴っている音源ごとに `tanksnd_interior_add_input(L, rep, x, gain)`
   (rep = `tanksnd_interior_rep_for_source(bank, "源の名前")`、x は音源の部分の出力 Pa·m、256 標本)。
   最後に `tanksnd_interior_render(L, left, right)` で耳の音圧 [Pa] の L/R。
   これは空間化しない 2ch の音として UE に出す(Steam Audio を通さない)。
4. ハッチ: `tanksnd_interior_set_state(L, state, 0.3)` で 0.3 s かけて切り替える。区切りの都合で始まりが
   85〜171 ms 遅れる。途中まで開いた状態の混ぜ合わせはまだ無い(閉と開の 2 つを切り替えるだけ)。
5. 無線のヘッドセット: `tanksnd_interior_set_headset(L, 1, seed, 1)`(ヘッドセットの減衰と通話のヒス 62 dB)。
6. メモリと計算量: 既定(`--points own`、音源 104 それぞれが自分の点)で乗員 1 人・状態 3 つで約 330 MB、
   1 コアで実時間の 66 %(104 音源すべてが鳴っているとき、ハッチの切り替え中は 77 %)。重いので:
   - 音声とは別のスレッドで回す(1 ブロック先に作る)、
   - `--points grouped`(64 点、約 40 % の見込み。ただしハッチを閉じたときの履帯・車外の音で全体 3.8 dB、
     帯域で最大 8.9 dB ずれる、作業メモ §10)、
   - 鳴っていない音源は自動で飛ばす(add_input を呼ばなくなった音源は約 300 ブロック = 1.6 s で計算から外れる)、
   のどれかで下げる。(上の値は 2026-12-24 に 3 段の不均一な分割へ直す前。畳み込みの時間は約半分になった、§13 の終わり)
7. 武装の車内の音は `interior_sources.json` の音源名で同じように入れる。
8. 2026-12-18(本拠レビュー v3)計算量を下げる仕組み:
   - **乗員を一人だけ計算**: `tanksnd_interior_create_crews(banks, n, crew, state, flags)` で乗員 5 人分のバンクを持たせ、計算するのは今の乗員だけ。
     プレイヤーが席を移ったら `tanksnd_interior_set_crew(L, crew, 0.3)`(ハッチと同じ交差フェード、その間だけ 2 人分)。
     メモリはバンクの数だけ要る(乗員 1 人・状態 1 つで約 110 MB)。
   - **別スレッド**: flags に `TANKSND_INTERIOR_THREAD`。畳み込みが専用のスレッドで回り、音のスレッドの呼び出しは待たず確保もしない。
     遅れは 1 ブロック(5.3 ms、`tanksnd_interior_latency_blocks`)。間に合わなかったブロックは無音になり `tanksnd_interior_overruns` で数える。
     このとき `tanksnd_interior_reset` は使えない。
   - **無音の音源を飛ばす**: ブロックの最大が 1e-9 Pa 以下の音源は、尾が消えたら計算しない(add_input を呼ばなくてもよい)。
   - 測った計算量(クラウド 1 コア、乗員 1 人): 104 音源すべて 66.5 %、1.07 s ごとに乗員を替え続けて 86.6 %、52 音源 29.9 %、26 音源 15.1 %。
9. 吸気: v1 の吸気(§4)は rep `intake` に入れる。焼いた伝達関数の吸気の点は `engine_deck.intake_grille` のまま。
10. 2026-12-18(本拠レビュー v4): 車内の Python がハッチ・取付点・内壁・縁を `tank_common/vehicle_frame.yaml` から読むようになったので、
    `data/interior/` は焼き直す(1 の手順。tank_common も最新を置く)。C++ のコードは変わらない(座標は焼いた伝達関数の中にある)。

## 11. 武装(`tanksnd_weapons_*`)

車両 1 両をまとめて鳴らすとき(§13)は、`tanksnd_vehicle_fire` がここの計算と砲の機構の音を一緒に鳴らすので、この節の手順は要らない。

tank_weapon_sound の blast.py・shock.py・dsp.bl_event・gunmech.recoil_sim を移したもの(12 場面で Python と一致、差 0.0000 dB)。

1. 起動時: `tanksnd_weapons_load("…/data/weapons.json", err, len)`。聞き手 1 人(普通はプレイヤー)に 1 つ。
2. 主砲を撃ったとき(ゲームのスレッドでよい、音声のスレッドの外):
   `tanksnd_weapons_shot(w, ammo, muzzle, bore, listener, t_shot, &info)`。
   muzzle は砲口の位置、bore は砲身の向きの単位ベクトル(どちらも車体座標。砲塔と仰角を回した値)、
   listener は聞き手の位置(同じ車体座標)。ammo は `tanksnd_weapons_ammo_index(w, "Pzgr39")`(Pzgr40、Sprgr、Gr39HL)。
   弾道を 0.5 ms 刻みで最大 6 s 計算するので約 0.7 ms。
3. 描く: `tanksnd_weapons_render(w, -1, buf, n, t_begin, 1.0f)` で `buf[0]` が射撃の時計で t_begin 秒の位置になる。
   1 発全体(`info.t_end_s` まで、1.5 km で約 4.4 s)を一度に描くと 2〜3 ms。窓に分けて描いても結果は同じ(試験で確認)。
   出てくるのは**聞き手の位置の乾いた音圧 [Pa]、直接音だけ**。UE では一発ものの音(USoundWave を手続きで作る、
   または Synth の再生)として聞き手の近くに鳴らし、Steam Audio の距離減衰・空気吸収・ドップラーは切る。
   地面の反射と空気吸収を足したいときは、事象ごと(`tanksnd_weapons_event` で種類・始まり・経路長)に
   `buf × r` を Pa·m として §8 の伝搬に通し、伝搬の遅れ r/c の分だけ早めに描く(爆風の近くでは衝撃波の
   速さで先に着くので、Python は手渡し半径 r_h より先の部分だけに吸収を掛けている。この差は小さい)。
4. 大きさに注意: 25 m で約 3.9 kPa(166 dB)、5 m で 34 kPa。UE の出力で必ず制限をかける
   (武装の試聴 WAV も「小さい音から」と書いてある)。
5. 後座: `tanksnd_weapons_recoil(w, ammo, &r)` で後座の速さ、長さ、後座の終わりと復座の時刻(車内の機構音の時刻合わせに使える)。
6. 移していないもの: §7。

## 12. 2026-12-17 の変更で、つなぐ側が気をつけること

- 補機の音源の番号: ファンの後(`FanGearbox` の次)に `TurretRing` が入り、旧 `TurretShell` 以降が 1 つずれた(13 個)。名前で引く
  (`tanksnd_aux_source_name`)ようにしておけば影響しない。
- 履帯: 2026-12-17 の履帯スレッドの直し(放射の係数 √(Q/4π) と √σ、衝撃の質量 30.1 kg、誘導輪の利得、全体の仮の調整 −7.4 dB)を
  C++ に入れ、data/track.json に焼いてある。
  Python の試聴 WAV と比べるときはこの値が入った版同士で比べる。
- 座標: すべて `tank_common/vehicle_frame.yaml` の車体座標(車体中心線が y = 0)。旧版の左履帯中心の原点
  (y −1.411)で置いた音源の位置は置き直す。
- `TANKSND_API_VERSION` は 3。2 で作った呼び出しは、補機の番号以外はそのまま動く。

### 2026-12-18(本拠レビュー v3)

- `TANKSND_API_VERSION` 3 → 4。`tanksnd_aux_input` の末尾に `smoke_fan`、`turret_azimuth` が増えたので、構造体は `{0}` で初期化する。
- `TANKSND_AUX_ALL` は 15(排煙ファン 8 を含む)。補機の音源は 15 個(排煙ファンの 2 つは末尾)。
- 駆動系: エンジントルクに補機の負荷が入り、v1 の負荷が上がった(4速 8.4 km/h 0.143 → 0.196、7速 27 km/h 0.452 → 0.502)。8速は全開近くになり 40 → 38 km/h。
- 武装: 到着時刻の小数部を残すようになった(旧は ±10.4 μs の丸め)。
- 車内: §10 の 8。

### 2026-12-18(本拠レビュー v4)

- `TANKSND_API_VERSION` 4 → 5。足した関数: `tanksnd_drivetrain_set_fan_stage`、`tanksnd_drivetrain_fan_stage`、`tanksnd_aux_fan_stage`。
  `tanksnd_aux_set_fan_stage` は走行中に使えるようになった(§4 駆動系・補機)。段を替えるときは駆動系と補機の両方に同じ段を渡す。
- `data/drivetrain.json` に `chain.aux_fan_k_by_stage`(段 1・2 の係数)と `chain.aux_fan_stage_default` が増えた(焼き直し済み。古い json でも動くが、段 2 の係数は 3.375 倍で出す)。
- 車内: 車内の Python(tank_interior_sound)が残りの座標を `tank_common/vehicle_frame.yaml` から読むようになった(tank_interior_sound の作業メモ_2026-12-17_修正.md §12)。
  C++ の車内は `tools/bake_interior.py` が Python を通して焼いた伝達関数を使うので、C++ のコードに車内の座標は無い。
  **`data/interior/` を焼き直す必要がある(本拠で `python tools/bake_interior.py`)**。古い焼き物のままだと、
  ハッチを開けたときの履帯などの車外の音(高い開口: 車長・装填手・脱出ハッチ)が旧い縁の扱いのままになる。

## 13. 車両 1 両をまとめて鳴らす(`tanksnd_vehicle_*`、API 6、2026-12-22)

§3〜§10 の部品をつないだもの。UE はこれを使う(`UE/TankSim/Source/TankSim/VehicleSound/`)。

- 1 ブロックは 3 段: `tanksnd_vehicle_begin`(駆動系・履帯・補機)→ 呼ぶ側で HL230 の排気と吸気(API 13 では補機も同時に回せる)→
  `tanksnd_vehicle_render`(両耳の音圧 Pa)。3 つの枠(frame)を使うと、続く 3 ブロックの 3 段を同時に回せる
  (出力は 2 ブロック遅れるだけで、1 本で順に回したときと同じ標本になる)。
- 車外: 音源を 19 個の点にまとめ、それぞれ §8 の伝搬と §9 の指向性を通し、簡単な頭(左右の時間差と頭の影、
  Python の `tprop/ear.py`)で両耳にする。ear.py は「試聴用、移植しない(ゲームでは Steam Audio)」と書かれているが、
  Steam Audio をまだ入れていないので仮に使う。
- 車内: §10 の焼いた伝達関数。車体を伝わる力(エンジンと変速機の取付、腕の軸受、トーションバー、起動輪)と
  機関室の中のエンジン本体の音も入る。このために、履帯の接触力・取付の力・エンジンのトルクを C API に出した。
- 冷却ファンの段は `tanksnd_vehicle_set_fan_stage`、クラッチの入・切は `tanksnd_vehicle_set_fans`(API 20)の 1 回で、負荷と音の両方が替わる。
- 設定は `data/vehicle_mix.json`(`tools/bake_vehicle_mix.py`)。車内の yaml・座標・伝搬の設定・気筒の間隔などを変えたら焼き直す。
- Python と違うところ: 車外の「機関室からの漏れ」に、代用の動弁の音の代わりにエンジン本体の音を入れた。砲手のペダルは 0.05 s でならす
  (Python の車内の場面は階段状なので、旋回の始めと終わりの砲塔の殻の音は Python のほうが 1.6〜4.4 dB 大きい)。
- まだ入っていないもの: 他の戦車。

確認(`sound/vehicle_check/`): `make_reference.py` で Python の基準を作り、`compare.py` で比べる。
UE はコンソールの `TankSim.VehicleSound.Scene <場面のファイル>` で同じ場面を鳴らし、`Saved/VehicleSound/` に Pa の WAV を書く。

- 2026-12-22: 旋回装置を砲塔の CAD に合わせた(リング 204 歯、油圧モーター 721 rpm、羽根 5 枚、モーターはポンプの箱)。C の窓口は同じ。
  `data/auxiliary.json` の駆動点が変わったので、**ライブラリと data は同じコミットのものを使う**(片方だけ新しいと読み込みに失敗する)。
- 2026-12-22: 駆動系を史料の変速機の構成(D 656/21 p.66)と CAD の歯数に合わせた(操向装置は p.42 で確定、変速機の歯数は写真と比からの推定。`tools/tank_drivetrain_sound/作業メモ_2026-12-22_変速機の構成と歯数.md`)。
  C の窓口は同じ。`data/drivetrain.json` の形が変わったので、ここでもライブラリと data は同じコミットのものを使う。
  C++ では `DrivetrainBlock::split` が `arr`(つめの輪が選んでいる段、-1 と 1〜8、中立でも残る)に替わった。
- 2026-12-22: 駆動系の打音と箱の放射を実測と比べて下げた(`tools/tank_drivetrain_sound/作業メモ_2026-12-22_車内の音量と実測の比較.md`)。
  `data/drivetrain.json` に `gear_noise.rattle_transfer` が増えたので、ライブラリと data を同じコミットでそろえる。C の窓口は同じ。
- 2026-12-22: 音源・耳・車体の形を砲塔・駆動系・車体の CAD に合わせた(`tools/tank_common/作業メモ_2026-12-22_CADに合わせた位置.md`)。
  `data/*.json` の全部と車体の回り込みの表が変わった。`data/interior` は各 PC で `tools/tank_hull_model/cad/build_hull.py`(空洞の STL)→
  `tools/tank_weapon_sound/scripts/make_interior_sources.py`(武装の WAV)→ `tools/bake_interior.py` の順に焼き直す。C の窓口は同じ。
- 2026-12-23(API 7): ホストが動かす車両に追従できるようにした(`tanksnd_vehicle_follow`)。毎ブロック、ブロックの終わりのクランクと左右の起動輪の回転数、
  段(-4〜8)、位置、転輪の上下・速さ・荷重・止めの力を渡す。運転の入力(`tanksnd_driver_input`)の `throttle` は、調速機とアイドルを含めた「全開トルク曲線に対する割合」になる。
  音の側では、履帯の車体側の端を起動輪と同じ速さで動かし、クランクを 15 ms の弱い力で引き寄せる。間のクラッチ・つめ・軸のねじれとガタ・ブレーキは音の駆動系が解くので、負荷はホストの走行から決まる。
  変速は音の側の手順(油圧、同期、つめ)で進み、後退では回転の向きと操向の左右を入れ替えて解く。使わなければ、音は API 6 と1標本も違わない。
  `clutch_pedal` はホストのクラッチそのもの(変速のために離している間は 1)を渡す。音の側の油圧は、つめが入るまでクラッチを開けておくことだけに使う(2つの小さい方)。
  `jump` では、軸のねじれと遊び歯車の速さも新しい速さから始める(前の速さのままだと、大きな打音が出る)。
  後退2〜4速の歯車の表を `data/drivetrain.json` に足したので、ライブラリと data は同じコミットでそろえる。
- 2026-12-23: 追従(`tanksnd_vehicle_follow`)のとき、軸がねじれきるまでの間、クランクを引き寄せる力が負荷を代わりに受けていた(1〜3速で1秒以上、歯車にかかる力が半分)。
  つめが入ってクラッチが滑っていない間は、履帯の車体側の端を少し遅らせて 0.1 秒で軸へ移す。試験場の1〜3速の軸の力の平均は 420 → 818 N·m(走行の計算のエンジンは 852 N·m)。追従を使わない音は同じ。
- 2026-12-23: ブレーキの摩擦音を下げた(`tools/tank_drivetrain_sound/作業メモ_2026-12-23_ブレーキの音.md`)。`data/drivetrain.json` に `brakes.roughness` が増えたので、
  ライブラリと data を同じコミットでそろえる。`data/interior` は焼き直さなくてよい。C の窓口は同じ。
- 2026-12-23: 車内の体を伝わる音を直した(`tools/tank_interior_sound/作業メモ_2026-12-23_床とエンジンの経路.md`)。
  変速機の取付けの力は箱の最初の壁の振動(260 Hz)より上だけを、4 点それぞれ別の全域通過フィルタを通して床と前面板へ入れる。
  エンジン本体の振動を、隔壁の輪(`engine_support_ring`)と後ろの柱(`engine_support_post0/1`)の力として足した。
  `data/vehicle_mix.json` の `gearbox_mounts` の形が変わり、`engine_support` が増えたので、ライブラリと data は同じコミットでそろえる。C の窓口は同じ。
  床の板の形と新しい力の点が変わったので、`data/interior` は各 PC で焼き直す(焼き直す前の伝達では新しい 3 点は鳴らず、変速機の取付けは旧の床のまま)。
- 2026-12-23(API 8): 主砲(`tools/tank_weapon_sound/作業メモ_2026-12-23_走行中の発砲音.md`)。撃つときにブロックの間で `tanksnd_vehicle_fire(v, &shot)` を呼ぶ
  (弾の名前、砲塔の角、仰角、次のブロックの頭からの遅れ)。車外と車内の両方が鳴る。§11 の計算(弾道と描画)は render の中で、
  聞き手の位置が分かってから行う。遠くでは爆風が音速より先に着くので、伝搬の遅れに収めるために、車外の全部を数 ms 遅らせる(11 m で 0.8 ms、100 m で 3 ms)。
  同時に鳴るのは 2 発まで。`TANKSND_GROUP_GUN` で切れる(`TANKSND_GROUP_ALL` は 31 になった)。
  データは `data/weapons.json` と `data/gun_shot.json`・`gun_shot.i16`(LFS。`tools/bake_gun_shot.py`)。なければ `-1` を返して鳴らない。`data/interior` は焼き直さなくてよい。
  外の音圧は 15 m で約 4 kPa なので、ホスト側で再生の大きさに直す(UE は `VehicleSound/Playback.h`)。
- 2026-12-23(API 9): エンジンの停止と始動。追従(`tanksnd_vehicle_follow`)のときだけ、ブロックの間で `tanksnd_vehicle_engine(v, TANKSND_ENGINE_STOP / START)`。
  クランクの回転はホストのもの(`motion.drive.crank`)で、始動中の値は `tanksnd_start_trace data <EngineStart.h>` が書く。音の側も同じ計算(`src/start_run.hpp`、乱数の種も同じ)を回し、
  始動機の音をエンジン本体と同じ道(機関室)から鳴らす。約 1.3 秒で始動機が離れ、その 1.5 秒後に自分で RUN に戻る。
  どの気筒が燃えるかは `tanksnd_vehicle_ignition` でホストの排気の計算へ渡す(`HL230ExhaustModel` の `Burns`)。燃えない気筒は空気を出し入れするだけになる。
  始動中と停止中は、絞りがアイドルの位置で止まっているとして、回転が落ちるほど吸気管の圧力が上がる(`bIdleStop`)。
  追従のとき、クラッチの後ろの軸に軸受と遊び歯車の引きずり 12 N·m(推定)を足した。油の抵抗だけだと、エンジンを止めた後も 30 秒ほど回って鳴り続けた。
- 2026-12-24(API 10): 主砲の反響(`tools/tank_weapon_sound/作業メモ_2026-12-24_反響と音量.md`)。`data/surroundings.json` の標高(Copernicus DEM、Point 174 の ±2.6 km、30 m 間隔。
  世界の原点がその地点、x が東、y が北)から、`src/echo.cpp` が撃つたびに計算する。呼ぶ側で足すことはない。ファイルがなければ反響なしで鳴る。
  別の場所や細かい標高は `tools/make_surroundings.py` で同じ形のファイルにする。聞き手と車両の `pos`・`pose` は世界座標で渡す(高さはその場の地面から)。
  発砲の経路だけ、伝搬のフィルターを最小位相にした(`tanksnd_prop_set_minimum_phase`)。既定は前と同じ零位相。
- 2026-12-24(API 11): 同軸機銃(`tools/tank_weapon_sound/作業メモ_2026-12-24_同軸機銃.md`)。ブロックの間で `tanksnd_vehicle_coax(v, 引き金, 仰角)`。発射の周期は音の側が回す。
  砲塔の向きは `begin` の入力から取る。データは `data/coax.json`・`coax.i16`(LFS。`tools/bake_coax.py`)。なければ `-1`。`TANKSND_GROUP_GUN` で主砲と一緒に切れる。
  車内の伝達関数は、終わりの 0.2 秒(音が届く前の成分が回り込んだ所)を読み込みのときに切る。`data/interior` は焼き直さなくてよい。
- 2026-12-24(API 12): 地面の上の履帯と、回した砲塔(`tools/tank_track_sound/作業メモ_2026-12-24_段差と空転.md`)。`tanksnd_vehicle_motion` の終わりに 4 つ増えた。
  `slide`(転輪ごとの滑る速さ)、`end_force`(前後の端の履帯を地面が押す力)、`hit`(このブロックの間に地面へ当たった速さ。鳴らすブロックにだけ入れ、次は 0)、`accel`(車体の加速度、止まっていれば 0)。
  0 のままなら、音は API 11 と同じ。履帯だけを使うときは `tanksnd_track_on_ground` を `process_follow` の前に呼ぶ。
  操縦手の席では、砲塔に載っている音源が `begin` の `turret_azimuth` に合わせて動く。`tanksnd_vehicle_set_interior` が自動で用意する(車内だけを使うときは `tanksnd_interior_set_turning` と `tanksnd_interior_set_turret`)。
  データは `data/turned_turret.json`・`turned_turret.i16`(LFS)。`data/track.json` と `data/vehicle_mix.json` も変わったので、ライブラリと data は同じコミットでそろえる。`data/interior` は焼き直さなくてよい。
- 2026-12-24: 変速の打音を直した(`tools/tank_drivetrain_sound/作業メモ_2026-12-24_変速の打音.md`)。C の窓口は同じ。`data/drivetrain.json` が変わったので、ライブラリと一緒に入れ替える。`data/interior` は焼き直さなくてよい。
- 2026-12-24(API 13): 席の計算を軽くした。操縦手の席で、いちばん長い段は 5.9〜6.2 → 3.1 ms、全部の段の合計は約 13 → 9 ms(2.1 GHz の Xeon、1 ブロックは 5.3 ms)。
  - 車内の畳み込みを 3 段の分割(256・1024・4096 標本)にした。0.51 秒より後は 1 kHz より下だけを計算する(500 Hz より上の響きは 0.35 秒までに消えていて、残りは焼くときの計算の
    回り込み)。前との差は、走行中の席の音で全体の −80 dB、どの帯域でも −73 dB 以下で、帯域の大きさは変わらない。車外の音は 1 標本も違わない。
  - `tanksnd_vehicle_separate_auxiliaries(v, 1)` を呼ぶと `begin` は補機(ファン・旋回・発電機)を計算しない。代わりに `tanksnd_vehicle_auxiliaries(v, frame)` を、同じ枠の `begin` の後、
    `render` の前に呼ぶ(エンジンの段と同時でよい)。結果は同じ標本。呼ばなければ前と同じ。UE は 4 つを同時に回す(`FTankVehicleSound::NumStages`)。
  - `data` も `data/interior` も変わらない。
- 2026-12-24: 爪と軸のばねと減衰を帯域ごとに合わせ直した(`tools/tank_drivetrain_sound/作業メモ_2026-12-24_変速の打音.md` 4 章)。段差の直後の変速で、床の 146 Hz が続いて大きくなる回が減る。
  C の窓口は同じ。`data/drivetrain.json` が変わったので、ライブラリと一緒に入れ替える。`data/interior` は焼き直さなくてよい。
- 2026-12-24(API 14): 着弾と弾帯(`tools/tank_weapon_sound/作業メモ_2026-12-24_着弾と弾帯.md`)。どちらもブロックの間で呼ぶ。
  - `tanksnd_vehicle_hit(v, &hit)`: 弾が着いた瞬間に 1 回(1 ブロックに 8 つまで)。`tanksnd_hit` は `{0}` で初期化する。場所は世界座標、`depth` は地面より上なら負。届くまでの時間は音の側が計算する。
    跳ねた後に空中で破裂したときは、`speed` 0・`bursts` 1 でもう 1 回呼ぶ。弾の名前は主砲の 4 種と `"sS"`(機銃弾)。
  - `tanksnd_vehicle_coax_belt(v, 残りの秒)`: 新しい弾帯が入るまでの秒。毎ブロック呼んでよい。0 から変わった時が最後の 1 発で、その後は引き金を引いても撃たない。
  - `data/weapons.json`・`coax.json`・`coax.i16` が変わったので、ライブラリと一緒に入れ替える。`data/interior` は焼き直さなくてよい。
  - UE では `DriveSound::FMoment` の `AddImpact` と `BeltChange` に入れる。
- 2026-12-24: 撃った瞬間と破裂の瞬間を軽くした。C の窓口も `data` も `data/interior` も変わらない。車外で、その 1 ブロックの render は主砲が 3.4〜3.6 → 0.6〜0.9 ms、
  榴弾の破裂が 2.0 → 0.7 ms(クラウド、10 回の最小)。鳴っている間のほかのブロック(最大 1.7 ms)より軽い。
  弾道は聞き手に衝撃波が着く所まで、爆風は立ち上がりだけを 16 倍で計算し、反響の見渡し(0.55 ms)は 8 ブロックに分ける(最も近い斜面の返事は 90 ms 後なので間に合う)。
  直接の音は同じ波形(差は最大値の 2e-6)。反響は乱数の並びが変わるだけで、大きさの差は 0.1 dB。
- 2026-12-30(API 15): 車体前方の機銃(`tools/tank_weapon_sound/作業メモ_2026-12-30_車体機銃.md`)。ブロックの間で `tanksnd_vehicle_bow_mg(v, 引き金, 左右の角, 上下の角)`。
  角は車体に対する銃の向き(rad、+ = 左・上)で、±15°、−7〜+20° で止める。弾帯の交換は `tanksnd_vehicle_bow_mg_belt(v, 残りの秒)`(同軸と同じ使い方)。同軸機銃と同時に撃てる。砲塔の向きは効かない。
  データは `data/bow_mg.json`・`bow_mg.i16`(LFS。`tools/bake_coax.py bow_mg`)。なければ `-1` を返して鳴らない。`TANKSND_GROUP_GUN` で切れる。
  口は伝搬の車体の箱の中にあるので、この道だけ箱の前端を前面板まで下げる(`tanksnd_prop_set_front`)。呼ばなければ、前からある音は 1 標本も違わない。
  `data/weapons.json` も変わった(値の表だけ)。車内の機関部の場所が変わったので、`data/interior` は `make_interior_sources.py` → `bake_interior.py` で焼き直す
  (焼き直さなくても鳴る。違いは 0.5 dB 以下)。
- 2026-12-30(API 16): 手回しの始動(`tools/tank_track_sound/engine_start/作業メモ_2026-12-30_手回し始動.md`)。追従のとき、`tanksnd_vehicle_engine` に 2 つ足した。
  - `TANKSND_ENGINE_HAND_CRANK`: 二人が後ろで回す。はずみ車が速くなり、約 45 秒でほぼいっぱい。`TANKSND_ENGINE_STOP` で手を離す(惰性で回り続け、鳴る)。
  - `TANKSND_ENGINE_HAND_LEVER`: レバーを入れる。1 回だけ。掛かれば自分で RUN、力が足りなければ自分で STOP に戻る。はずみ車が止まっていれば何もしない。
  - `tanksnd_vehicle_hand_crank_rpm(v)`: 手回しの回転数(はずみ車はその 143 倍)。
  - `tanksnd_vehicle_set_hand_crank(v, rpm)`: ホストの手回しの回転数を渡す。`HAND_CRANK` と `HAND_LEVER` の直前に呼ぶと、画面と音が必ず同じ段を選ぶ(音を切っている間に回した場合も)。
  - ホストが渡すクランクの回転は `UE/.../Mechanism/EngineStartHand.h`(`tanksnd_start_trace data hand <EngineStartHand.h>` が書く)。手回しの速さを 2.5 rpm 刻みの 28 段に丸め、
    段ごとに 1 本の回転の線がある。音も同じ段に丸めて同じ計算を回す。燃える気筒は `tanksnd_vehicle_ignition` で、電動と同じ。
  - `data/engine_start.json` と `data/vehicle_mix.json`(音源 1 つ `hand_crank_port`)が変わったので、ライブラリと一緒に入れ替える。`data/interior` は焼き直さなくてよい。
    `vehicle_mix.json` は音源の欄だけを足した。`bake_vehicle_mix.py` を今の numpy・scipy で全部焼き直すと `hull_shake` の値が 5 桁目で変わる。
- 2026-12-30(API 17): 坂と丘(`tools/tank_propagation_sound/作業メモ_2026-12-30_坂と丘.md`)。ブロックの間で `tanksnd_vehicle_set_terrain(v, 高さの列, 点の数)`。
  - 車両の原点から聞き手まで、まっすぐな線の上の地面の高さを等間隔で渡す(両端を含む、m、上が +、基準は何でもよい)。129 点ならそのまま使い、ほかの数は間を直線で埋める。
  - 聞き手の z は今までどおり「自分の足元の地面からの高さ」。高低差は高さの列から足される。
  - 毎ブロックでなくてよい。50 ms ごとで十分(中で 50 ms ほどかけてなめらかに移る)。点の数 0 で平地に戻る。入り切りの瞬間は音が段になるので、カメラが飛ぶときに合わせる。
  - エンジン、履帯、補機、主砲、機銃の全部に効く。着弾(`tanksnd_vehicle_hit`)には効かない。山びこは `data/surroundings.json` の地形をもう使っている。
  - `data/propagation.json` に `terrain` が増えた。古いデータでも既定の同じ値で動く。`data/interior` は焼き直さなくてよい。
- 2026-12-30(API 18): 履帯のきしみ(`tools/tank_track_sound/作業メモ_2026-12-30_きしみ.md`)。`tanksnd_vehicle_set_squeal(v, 状態, dB)` を 1 回呼ぶ。
  - 状態は `TANKSND_SQUEAL_DRY`(乾いた土ぼこりとさび)、`WET`(ぬれた土)、`MUD`(泥が詰まった)、`OFF`。何も呼ばなければ `OFF` で、1 標本も違わない。1943-04-24 は `DRY`。
  - dB は `track_sound.yaml` の `squeal.gain_db`(-10、2026-12-31 に録音 3 本と比べて決めた)に足す。
  - ホストが足して渡す値はない。張力は音の駆動系の起動輪の力、横の力は `tanksnd_vehicle_follow` の向き・速さ・輪の荷重から出す。
  - 音は今ある音源(起動輪、誘導輪、転輪の前・中・後ろ)に足すので、置き場所は増えない。計算は両側で 1 ブロック約 0.5 ms。
  - `data/track.json` に `squeal` が増えた。ライブラリと data を同じコミットでそろえる(古い `track.json` では読み込みに失敗する)。`data/interior` は焼き直さなくてよい。
- 2026-12-31(API 19): きしみが出たり消えたりする(`docs/hills_squeal_2026-12-30.md`)。呼び方は変わらない。`data/track.json` に `squeal.patch_*` が増えたので、ライブラリと一緒に入れ替える。
- 2027-01-01(API は 19 のまま): 主砲の爆風が、閉めた車内へ 7 つのすき間から入る(`docs/gun_inside_2027-01-01.md`)。呼び方は変わらない。`data/gun_shot.json`・`gun_shot.i16`(LFS)を
  ライブラリと一緒に入れ替える。`data/interior` に点が 6 つ要る: `python tools/bake_interior.py --add`(乗員 1 人・状態 1 つで約 2 分、ほとんどは音源の一覧作り)。
  「these points are somewhere else now」と出て止まったら、全部を焼き直す。足すまでは、装填手のハッチからの分だけが鳴る。
- 2027-01-01(API 20): 冷却ファンのクラッチ(`tools/tank_aux_sound/作業メモ_2027-01-01_ファンのクラッチ.md`)。
  - `tanksnd_vehicle_set_fans(v, 0|1)` で切る・つなぐ。何も呼ばなければつながったままで、1 標本も違わない。今の状態は `tanksnd_vehicle_fans(v)`。
  - 切るとファンと、その歯車(かさ歯車も)が惰性で回って止まり、羽根の音・風の音・歯車の音が全部消える。つなぐと滑りクラッチがファンを回転まで連れて行く。
  - `tanksnd_vehicle_fan_speed(v, 0|1)` は左・右のファンの今の速さ [rad/s]。見た目の回転はこれに合わせると、音と止まり方がそろう。
  - ホストに付いて走るとき(`tanksnd_vehicle_follow`)は、ファンの負荷はホストの燃料にもう入っているので、ライブラリは v1 の負荷に足さない。ホストは燃料の計算からファンの分を抜くだけでよい。
  - `data/auxiliary.json` と `data/drivetrain.json` に欄が増えた。ライブラリと data を同じコミットでそろえる(古い data では読み込みに失敗する)。`data/interior` は焼き直さなくてよい。
- 2027-01-01(API は変わらない): 中立のとき `clutch_pedal` は 0 を渡す(変速中だけ 1)。1 を渡すと変速機の中が止まり、停車中の歯車の音が消える。`data/drivetrain.json` の推進軸の値も変わったので一緒に入れ替える
  (`docs/idle_gearbox_2027-01-01.md`)。古い値のままだと、停車中の席が約 17 dB(A) 大きい。`data/interior` は焼き直さなくてよい。
