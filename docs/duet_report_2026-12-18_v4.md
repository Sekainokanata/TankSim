# 報告: 本拠のレビュー v4 への対応 2026-12-18

元: tank_fix_2026-12-17/review_2026-12-18_v4.md。上から順に全部済みました。main への push・merge はしていません。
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

## 本拠でやること
- C++ のビルドとテスト(C API 版 5)、UE へ段を渡す配線。
- `tank_sound_cpp/tools/bake_interior.py` で data/interior/ を焼き直す(車内の Python の座標を変えたため)。
- 段・アイドル回転・71.8 Hz・履帯の最終の音量はこれまでどおり本拠で決める。
