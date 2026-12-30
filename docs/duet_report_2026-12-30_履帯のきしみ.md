# Duet 報告: 履帯のきしみ(W8、2026-12-30)

依頼: `duet_paste_2026-12-30.md` の W8。乾いたピンとガイド歯のきしみを、摩擦から鳴らす。

## 0. 先に: 走行の計算にない値

`TigerDrive` は**履帯の張力**と**転輪ごとの横の力**を渡していない。今渡している値だけで動くように、張力は音の駆動系の起動輪の力から、横の力は車体の向き・速さ・輪の荷重から出した。`TigerDrive` は変えていない。

## 1. 結論

- **きしみが鳴る。** `tanksnd_vehicle_set_squeal(v, 状態, dB)` を 1 回呼ぶだけ(API 18)。呼ばなければ、前と 1 標本も違わない。
- **旋回でいちばんはっきり聞こえる。** 11 m 後ろのカメラで、走行音 78 dB(A) に対して 85 dB(A)。直進の時速 10 km では 96 に対して 81、時速 27 km では 109 に対して 84 で、走行音に隠れる。
- **乾いた・ぬれた・泥で変わる。** 旋回で 85、74、38 dB(A)。
- **大きさの実測は見つからなかった。** 計算のままの上限から 10 dB 下げて置いてある。動画と比べて `squeal.gain_db` の 1 つの値で決めてほしい。

## 2. 作ったファイル

| ファイル | 中身 |
|---|---|
| `ThirdParty/tanksnd/src/squeal.cpp`、`include/tanksnd/squeal.hpp`(新しい) | 摩擦と固有振動の計算、片側 16 か所 |
| `tanksnd_c.h`、`c_api.cpp`、`vehicle_mix.cpp` | `tanksnd_vehicle_set_squeal`、`tanksnd_drivetrain_track_pull`、API 18 |
| `ThirdParty/tanksnd/data/track.json`、`tools/tank_track_sound/track_sound/params/track_sound.yaml` | 値と出どころ(`squeal`) |
| `ThirdParty/tanksnd/tests/test_squeal.cpp`、`tests/ref/squeal.json`、`tools/tank_track_sound/track_sound/squeal_check.py` | 試験と、細かい刻みの別の計算 |
| `sound/drive_check/main.cpp`、`check.py` | `squeal=`、`cruise=`(速さを保つ)、場面 `squeal` |
| `sound/samples/squeal_{10kmh,27kmh,turn,stop}_{with,without}_2026-12-30.m4a` | 試聴用 8 本(11 m 後ろのカメラ、乾いた土) |

## 3. 結果

11 m 後ろのカメラ、土、乾いた状態。dB(A)

| 場面 | 走行音 | きしみ | 合わせた増え方 | きしみの中心 |
|---|---|---|---|---|
| 直進 時速 10 km | 96 | 81 | +0.1 | 約 1.2 kHz と 5 kHz |
| 直進 時速 27 km | 109 | 84 | 0 | 約 5 kHz |
| 1 速の急旋回(時速 2.5 km、毎秒 11°) | 78 | 85 | +7.7 | 約 1 kHz |
| 直進 時速 5.4 km | 87 | 82 | +1.2 | 約 1.8 kHz |
| 止まる直前(時速 0.8 km) | 65 | 61 | +1.4 | 約 1.2 kHz |
| 急旋回、ぬれた土 / 泥 | 78 | 74 / 38 | +1.5 / 0 | |

操縦手の席では、急旋回で走行音 89 に対して 58、ほとんど聞こえない(空気を通ってくる分だけ)。

比べたもの:

| 項目 | 資料 | 計算 |
|---|---|---|
| 鳴く・鳴かないの境目 | 一次の理論(1 つの固有振動) | 3 通りとも一致、消える速さは 15 % 以内 |
| 大きさ | 同じ式を 16 倍細かい刻みで解いた値、12 通り | 1.5 dB 以内 |
| 鉄道のきしみ | 車輪から 0.9 m で最大 130 dB([Rudd の値の引用](https://publications.lib.chalmers.se/records/fulltext/204883/204883.pdf)) | 旋回で 1 m に 109 dB(下げる前は 119) |
| 鉄道のきしみの高さ | 450 Hz〜8 kHz([総説](https://eprints.soton.ac.uk/421407/1/P246_Thompson_A_state_of_the_art_review_of_curve_squeal_noise_FINAL.pdf)) | 0.5〜5 kHz |
| 乾くと鳴き、ぬらすと止まる | 重機の使用者の話([掲示板](https://www.planttalk.co.uk/threads/squealing-noisy-tracks.3194/)) | ぬれた土で −11 dB、泥で −47 dB |

**戦車や重機の鋼の履帯のきしみを測った値は見つからなかった。** 米軍の M60・M113 の報告([AD0702259](https://apps.dtic.mil/sti/pdfs/AD0702259.pdf)、[ADA069519](https://apps.dtic.mil/sti/pdfs/ADA069519.pdf))にもきしみの記述はない。

## 4. 推定した所と、影響の大きさ

| 推定 | 値 | 1 m での変わり方(直進 10 km/h / 旋回) |
|---|---|---|
| 全体の大きさ `gain_db` | −10 dB(範囲 0〜−20) | そのまま足される |
| 止まっているときの摩擦係数(乾いた) | 0.5 | 0.35 で −1.5 / −2、0.7 で +7.5 / +2 dB。0.35 では 27 km/h が −23 dB(ほぼ鳴かない) |
| 摩擦の下がり方 | 鉄道の鋼どうしの式をそのまま | 7 割にすると −1 / −1.5、27 km/h は −10 dB |
| ガイド歯の前後の動きやすさ | 横向きの半分 | 1/4 で 0 / −2、同じにすると 0 / +1 dB |
| 歯が当たる高さ | 70 mm | 30 mm で 0 / −3.5 dB |
| 直進で歯が触れる力 | 輪の荷重の 3 % | 時速 1 km だけ、1 % で −25、10 % で +8 dB |
| 振動の失われ方 | FEM の表のまま | +0.03 で −4 / −1.5、27 km/h は −25 dB |
| リンクごとのばらつき | 0.4 | 0 で +2 / +1 dB |

旋回の大きさはどの推定にも鈍い。時速 27 km の約 5 kHz は推定しだいで消えるが、走行音に隠れている。

**リンクの形と質量**: 張力にはピン込みの 30.1 kg(CAD のリンク 26.76 kg)、鳴き方には今の CAD の形(接地側の桟 2 本、76 mm)の固有振動を使った。桟 1 本・100 mm に直すと、質量が 3 割重くなっても直進 +3 dB、旋回 0 dB。固有振動数は変わるので、形を直したら `fem/modal.py` で表を作り直してほしい(高さが変わる。大きさはあまり変わらない見込み)。

## 5. 本拠で決めてほしいこと

1. **きしみの大きさ。** 動画の旋回の場面と比べて `gain_db` を決める。おすすめは、まず今の −10 dB で比べる。
2. **場面ごとの状態。** おすすめは 1943-04-24 を `DRY`、沢の湿った底を走った後の数分だけ `WET`。
3. **`TigerDrive` から張力と横の力を渡すか。** おすすめは今のまま。渡せば、段差や斜面の横の力も入る。

## 6. 本拠でやること

- UE: 作った直後に `tanksnd_vehicle_set_squeal(v, TANKSND_SQUEAL_DRY, 0)` を呼ぶ。ほかに渡す値はない。使い方は `INTEGRATION.md` §13。
- `data/track.json` をライブラリと一緒に入れ替える(古い data では読み込みに失敗する)。`data/interior` は焼き直さなくてよい。
- MSVC でのビルドと検査(ctest は 18 本になった)。計算は両側で 1 ブロック約 0.5 ms 増える(クラウドの Xeon。1 ブロックは 5.3 ms)。

## 7. 検査

- ctest: 18 本とも合格(`test_squeal` を足し、`test_vehicle` に旋回の検査を足した)。
- `sound/drive_check/check.py`: 全部合格(場面 `squeal`。旋回で聞こえ、止まると消える)。
- 呼ばないときの車両・砲・機銃の音: 前のライブラリと 1 標本も違わない。
- g++ `-Wall -Wextra -Wshadow`: 警告 0。鳴っている間のメモリ確保なし。
