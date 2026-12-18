# 報告: 本拠のレビュー v4 への対応 2026-12-18

元: tank_fix_2026-12-17/review_2026-12-18_v4.md と、本拠の MSVC ビルドの指摘 4 点(2026-12-18 12:33 UTC、7 章)。どちらも全部済みました。main への push・merge はしていません。
旧 → 新の数値と根拠は各フォルダの作業メモにあります。zip は 10 個(フォルダごと)で、D:\TankSim\Duet提案\ に上書きしてください。fem/out/shapes_*.npy と車内の cache/ は作り直せるので入れていません。
同じ中身を GitHub の duet ブランチ(本拠が作った小文字の duet。tools/tank_*、ThirdParty/tanksnd の並び)にもコミットしました(push の結果は末尾)。

## 1. vehicle_frame に足す(座標のスレッド)

足した節(既存の値は 1 つも変えていない): `armor`(板厚と傾き、hull.yaml の写し、出典 R 3章)、`nose`、`hull_inner`(内壁 = 外形 − 板厚)、`interior`(車内の点)、`mounts`(取付点)、`hatches`(開口 7 か所の位置と法線)、`weapon_interior`(weapon.yaml の interior_layout 17 項目をそのまま移設)。turret に `ring_bearing_od` 2.100(D 11章)。
式は項目に value と並べて `expr`(または `expr_x/y/z`、`uvw_expr`)で持ち、`python3 tank_common/vframe.py` が全部計算して value と比べます(許容 0.5 mm、合わないと終了コード 1)。今は 25 個すべて一致。

| 項目 | 式 | 値 m |
|---|---|---|
| hull_inner.upper_half_width | hull.upper_half_width − armor.upper_side = 1.570 − 0.080 | 1.490 |
| hull_inner.lower_half_width | hull.lower_half_width − armor.lower_side = 0.960 − 0.060 | 0.900 |
| hull_inner.floor_z | hull.belly_z + armor.belly = 0.470 + 0.025 | 0.495 |
| hull_inner.roof_underside_z | hull.deck_z − armor.roof = 1.780 − 0.025 | 1.755 |
| hull_inner.firewall_front_x | hull.firewall_x + armor.firewall/2(隔壁の板厚 0.010 は推定) | −2.555 |
| nose.bottom_x | 1.250 − (1.230 − 0.780)·tan 25° | 1.0402 |
| interior.track_force_x_range | [hull_inner.firewall_front_x, 0.900] | [−2.555, 0.900] |
| interior.firewall_center | (firewall_x, 0, (floor_z + roof_underside_z)/2) | (−2.560, 0, 1.125) |
| interior.pump_floor_point | (auxiliary.traverse_pump の X, Y, hull_inner.floor_z) | (−1.300, 0.211, 0.495) |

車内 paths.py の確かめ:
- **y ±1.49** は数値として内壁 hull_inner.upper_half_width と一致。ただしコードはこれを「車外の音が回り込む外の縁」と「車体の下にあるか」の判定に使っていた。車内のスレッドが外の縁を外形 ±1.570(高さ 1.78、sponson_outer_top_edge)、車体の下の判定を下部車体の外形 0.96 に直した(下の 6 (a))。
- **前面 x 1.05** は内壁ではなく、ノーズ板の下の角の外面 nose.bottom_x 1.0402(z 0.78)のこと。interior.bow_edge (1.0402, 0.780) として足し、車内はそこから読む。
- 防火壁の中心の z は 1.1(出典なし)→ 1.125(床と天井の下の面の中点)。

旋回ポンプの床: X −1.25 → −1.300(補機の traverse_pump にそろえた)、Z 0.50 → 0.495。取付点の Y は旧 0.411/−0.409 などを ±0.410・±0.210 の左右対称に(1 mm)。

読む側の切り替え(全部済み): 車内 sources.py・paths.py・params.py(interior.yaml の同じ値は「控え」と注記)、武装 layout.py(weapon_interior を控えなしで読む。weapon.yaml から interior_layout を外した)、C++ は bake_interior.py で焼き直すだけ(本拠)。補機・伝搬・車体は変更なし。

### grep の結果(全文は tank_common/作業メモ_2026-12-17_座標.md の末尾)
座標の定義は vehicle_frame.yaml の 1 か所になりました。残る数は次だけです。
1. 読めないときだけ使う控え: v1 engine.py outlet_positions、補機 position_fallback_uvw、interior.yaml の crew・apertures など、weapon.yaml positions(ref 付き、実行時は sources.json の値)、weapon_2026-12-16.yaml.bak(古い控え、読まれていない)。
2. 車体モデルの入力: hull_model の cad/sources.py・hull.py(寸法からの計算)、BEM と C++ hull_lookup.py・bake_hull.py の旋回軸 X −1.300(turret.axis_x と同じ値)。
3. 既定値: 履帯 render.py の track_y_left 1.411(実行時は vehicle_frame の値を渡す)。
4. 試験・試聴の条件: 駆動系の単体試聴の聞く位置と車外へ漏れる点 (−1.0, 0, 1.9)、補機の EARS、伝搬 verify.py・make_wavs.py・make_full_mix.py、C++ render_offline.cpp と ref_prop.py。
5. 座標でないもの(箱・板の大きさ、武装 dsp/cfd の係数 1.05 など)。

## 2. アイドルの IMEP(v1 のスレッド)
800 rpm、負荷 0.006 で、IMEP 2.03 bar、摩擦 1.12 bar、ポンプ損失 0.85 bar(吸気弁が閉じるときの圧 0.197 bar)、差し引き 0.05 bar = 9.4 N·m で釣り合う。筒内の最高圧 5.6 bar(上死点後 36°)、排気弁が開くとき 1.20 bar・1960 K。負荷の定義は変えず、排気の音と全体ミックスも変わらない。詳しくは tank_engine_v1/作業メモ 12章、sound/out/idle_balance_2026-12-18/。

## 3. hiss_lighthill_k
3.0e-5 のまま。

## 4. 冷却ファンの段を実行中に切り替える
- Python(補機): `fan.stage_default` 1(auxiliary.yaml)。`auxsound.fan.render(w_engine, stage=…)` の stage は整数、標本ごとの配列、[(時刻 s, 段), …] のどれでもよい(2 以外は 1)。段が変わるとその瞬間に駆動の比が段で変わり、左右の滑りクラッチ(140 N·m)がファンを新しい回転まで運ぶ(滑りの音つき)。load.py の軸動力・クランクのトルクも標本ごとの段を受ける。新しい場面 `fan_stage_switch_2000rpm`(3 s で 2 段、8 s で 1 段)。
- 段を固定した音は前と標本まで同じ(全 25 本の WAV の音のデータが一致)。
- C++: C API を版 5 にした。`tanksnd_aux_set_fan_stage(a, stage)` と `tanksnd_drivetrain_set_fan_stage(t, stage)`(UE からどのスレッドでも呼べる。次の process() の頭で効く。両方に同じ段を渡す)。初期値は段 1。
- Python と C++ を同じ回転で比べた(tank_sound_cpp/tools/check_fan_stage.py): 2,500 rpm で 2.0 s に切り替え、再び同期するのは 1→2 が 2.25 s、2→1 が 2.13 s、滑りの最大動力 43,821 W で一致。左右の回転の差は最大 1.5e-5 rad/s(比で 3e-8)、出口の音の差 +0.00 / −0.04 dB。許容を外れたものは 0。
- 2,000 rpm(Python): 滑りが終わるまで 0.169 s(1→2)、0.112 s(2→1)。WAV: 車外の後ろ 75.0 dB、車内 69.9 dB。

## 5. 排煙ファンの推定
そのまま(変更なし)。

## 伝搬と全体ミックスの作り直し
入力が変わっていないことを確かめるため作り直した。WAV 98 本の音のデータは前回とすべて同じ、render_report.json も計算時間の欄だけが違う。武装は 113 本の WAV、interior_sources.json、render_report.json が標本まで同じで、照合は 18/18。

## 6. 本拠で判断してほしいこと
(a) **車外の音が回り込む縁を内壁 ±1.49 から外形 ±1.57 に変えた**(車内のスレッド。車体の下の判定は 0.96、前の縁は (1.0402, 0.78))。
   - 1 本の経路では、左の履帯 → 車長のハッチの 500 Hz の減衰が 23.5 → 12.5 dB(装填手 23.2 → 16.1、脱出 23.5 → 17.5)。
   - 車内の全体 dB(A) は 7 場面 × ハッチ 3 状態 × 5 人のどれでも差 0.1 dB 以下。履帯の分はハッチを開けた状態で最大 +0.4 dB(発進と変速、4速の加速の車長)。
   - この形の直しでよいか、本拠で決めてください。
(b) **interior.yaml の engine_mount_spacing 0.90 と取付点 ±0.41(間隔 0.82)が合っていない**。0.82 にすると取付の力が +0.8 dB。今は 0.90 のまま。どちらを正とするか決めてください。
(c) (参考)アイドルの残留ガスを入れると吸気 0.35 bar・最高圧 6.0 bar・排気 +0.5 dB になるが、全開のトルクが 1683 → 1313 N·m に下がって合わせ直しが要るので見送った(v1 の作業メモ 12章)。
(d) **C++ の置き場所**: INTEGRATION.md は指摘のとおり `D:\TankSim\tools\tank_sound_cpp\` にしましたが、GitHub の duet ブランチでは本拠のコミット ea6a66c の並び(ThirdParty/tanksnd)のまま入れています。リポジトリの並びもそろえるかは本拠で決めてください。

## 7. 本拠の MSVC ビルドの指摘への対応(4 点)
本拠: Windows、MSVC 14.50、/W4 でエラーなし、ctest 10/11。クラウドの確かめは g++ で、MSVC での確かめは本拠の作業です。詳しくは tank_sound_cpp/作業メモ_2026-12-17_cpp.md 13章と tank_common/作業メモ_2026-12-17_座標.md の末尾。

### 7.1 drivetrain_vs_python の 04_brake → 照合の側を直した(音とモデルの式は変えていない)
- 原因は付着と滑りの切り替えではありませんでした。ブレーキの摩擦は LuGre で連続なので、切り替えのしきい値がありません。
- 止まった後に軸がゆっくり戻り、犬歯クラッチと樽形継手のすき間の端に当たります。その当たる時刻が遅い動きで決まるので、計算の 1e-13 の差で 1 ステップずれ、トルクの山が別のサンプルに入ります。g++ で係数を 1 つだけ (1 + 1e-13) 倍すると、MSVC と同じ大きさ(範囲の 1e-3 前後)の誤差が出ました。ほかの 8 場面は同じ揺れで 1e-6 以内です。
- そのため、ヒステリシスではなく照合を直しました(`tank_sound_cpp/tools/compare_drivetrain.py`)。トレースは今までどおりサンプルごとに比べ、外れたトレースだけを統計で判定します。条件は、許容を超えたサンプルが 1 % 以下、実効値の差が相対 1e-5 以下、平均の差が実効値の 1e-5 以下です。
- 本当の誤りは今も落ちます。K_BR_MUK を 1e-4 変えると 20 % のサンプルが外れ、K_JE を 1e-6 変えても 2 件落ちます。
- 力の大きさでは、止まった後のがたつきだけで決まる `gearbox/main_1` の 1 点だけ、許容を 4 dB にしました(1e-13 の揺れで −0.03〜+3.01 dB 動くため)。音の照合(音源ごとの実効値と 1/3 オクターブ)は変えていません。
- g++ で 9 場面すべて合格、ctest 12/12。

### 7.2 MSVC の C4819 → /utf-8
`tank_sound_cpp/CMakeLists.txt` の MSVC の設定を `/W4 /permissive-` から `/W4 /permissive- /utf-8` にしました。g++ 側は変えていません。

### 7.3 Python の encoding="utf-8"
- 全モジュール(tank_* と tank_engine_v1、tank_common)で、テキストの read_text / write_text / open / Path.open のうち encoding が無いものを、構文木で拾って直しました。grep では複数行の呼び出しを見落とすためです。バイナリ("b" のモード)と、wave・tarfile などの別のモジュールの open は対象外です。
- **66 ファイル 151 か所を直し、残りは 0**(この報告を作る直前にもう一度数えて 0)。最初の check_v1_load.py:34 を含みます。直したファイルの一覧は座標の作業メモの末尾にあります。
- 数える道具は `tank_common/tools_add_utf8_encoding.py`(引数なしで数えるだけ、`--apply` で直す)。
- そのままにしたもの: tank_engine_v1/sound/cpp_check/compare.py が build.bat の出力を読む encoding="mbcs"(Windows のコンソール用で正しい)、subprocess の text=True(C++ の出力は ASCII だけ)。
- 音が変わらないことの確かめ: 補機の場面 52 本と全体ミックス 81 本の WAV が前と同じ、焼いた C++ のデータ 6 個がバイト単位で同じ、武装の照合 18/18、vehicle_frame の式 25/25。
- 武装の weapons.json は焼き直すと params.interior_layout が無くなります。v4 で weapon.yaml から vehicle_frame へ移したためで、C++ はこの値を読みません。新しいものを入れています。

### 7.4 置き場所の表記 → D:\TankSim\tools\tank_*\
- tank_interior_sound/INTERFACE.md 3 行目と車内の作業メモ 7 章: `D:\TankSim\sound\interior\` → `D:\TankSim\tools\tank_interior_sound\`
- tank_drivetrain_sound/WORKLOG.md 7 章: `D:\TankSim\sound\drivetrain\` → `D:\TankSim\tools\tank_drivetrain_sound\`
- tank_sound_cpp/INTEGRATION.md: `D:\TankSim\ThirdParty\tanksnd\` → `D:\TankSim\tools\tank_sound_cpp\`(cd の 2 か所と Build.cs の例 `../../tools/tank_sound_cpp` も)

### 7.5 あわせて直したもの: bake_aux.py
v4 で増えた場面 `fan_stage_switch_2000rpm` が bake_aux.py の場面の一覧に無く、焼くときの照合で止まっていました。照合から外さず一覧に足し、C++ の render_offline も場面の段の切り替えを読むようにしました。auxiliary.json を焼き直しています(違いはこの場面と params.fan.stage_default だけ)。C++ は段を次のブロックの頭で替えるので Python より 2.7 ms 遅れます。切り替えから 1 s の間だけ ±6 ms のずれを許して比べ、7 音源とも許容内です(compare_aux.py 13 場面すべて合格)。

## 本拠でやること
- C++ を MSVC でビルドし直して ctest(今は 12 本。04_brake と /utf-8 の確かめ)、C API 版 5、UE へ段を渡す配線。
- Python のツールは cp932 の Windows でもそのまま動くはずです(encoding を全部つけた)。落ちる所があれば教えてください。
- `tank_sound_cpp/tools/bake_interior.py` で data/interior/ を焼き直す(車内の Python の座標を変えたため)。
- 段・アイドル回転・71.8 Hz・履帯の最終の音量はこれまでどおり本拠で決める。

## push の結果
- v4 の本体: duet ブランチにコミット 71c1428「Duet review v4: vehicle_frame inner walls, runtime fan stage」を push 済み(c747796 の次)。
- 7 章の 4 点: コミット 039a22b「Duet v4: MSVC build feedback (04_brake compare, /utf-8, encoding, paths)」を push 済み(71c1428 の次)。新しいテストの参照 `ThirdParty/tanksnd/tests/ref/aux_fan_stage_switch_2000rpm.json` も LFS で上がった。最初は LFS の接続先 lfs.github.com がクラウドから通らず失敗したが、許可してもらってから同じコミットをそのまま push した。
- この報告の push の節の書き直しは、そのあとのコミットで入れた。
- main には push も merge もしていません。tools/tank_engine_v1 の改行(CRLF と LF)だけが違うファイルはリポジトリのままにしました。
