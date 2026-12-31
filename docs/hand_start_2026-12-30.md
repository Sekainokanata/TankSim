# 手回しで始動する(2026-12-30)

エンジンが止まっているときに `Shift`+`X` で二人が回し始め、もう一度 `Shift`+`X` でレバーを入れる。`X` で手を離す(はずみ車は惰性で回り続ける)。

- 計算と音: Duet の W6(`docs/duet_report_2026-12-30_手回しの始動機.md`、API 16)。
- 回す速さ: `Mechanism/HandCrank.h`。`EngineStartHand.h` の表の上を進み、手を離すと下がる。
- レバーの後: 電動の始動と同じ所(`TigerDrive.cpp`)で、クランクが `EngineStartHand.h` の 28 本の線のどれかに従う。`FInput::StartLevel` が線の番号、負なら電動。
- 音へ: `DriveSound::FMoment` の `Engine` と `HandCrankRpm`。

## Duet の報告を確かめた結果
- tanksnd の ctest 16 本、`sound/drive_check`、`sim/drive_check` は全部合格。
- 15 秒回してレバー: 56 rpm まで回って止まる。34 秒回してレバー: 掛かって 1,140 rpm、その後 803 rpm のアイドル。画面と音の回転の差は平均 4 rpm。

## tanksnd に足したもの
`tanksnd_vehicle_set_hand_crank(v, rpm)`。音の側も自分で手回しを計算していて、掛かる境目(46〜47 rpm)の近くや、音を切っている間に回した場合に、画面では掛かり音では止まることがありえた。レバーの直前に画面の値を渡し、必ず同じ線にする。API の番号は 16 のまま(main にはまだ入っていなかったため)。

## 本拠で決めたこと
| 点 | 決めたこと | 理由 |
|---|---|---|
| 回す時間 約 45 秒 | そのまま | 兵士の腕の出力の実測から出た値。急ぐときは電動(`X`)がある |
| 掛かる境目 | 毎回変えず、回転の線は決まった 28 本 | 画面と音が同じ表を使うため |
| 電動始動機の減速比(音 13.0、CAD の歯数 9.4) | 今は変えない。次に電動の始動を触るときにそろえる | `EngineStart.h` と音を一緒に作り直すことになる |

## Duet に伝えること
- `ThirdParty/tanksnd` に上の関数を足した(`hand_run.hpp`、`vehicle_mix.cpp`、`tanksnd_c.h`、`test_vehicle.cpp`、`INTEGRATION.md`)。W7・W8 の前に duet を取り込んでほしい。
- `sound/drive_check/main.cpp` の `crank`・`lever` は、UE と同じ `TigerDrive` と `DriveSound` を通るようにした。

## 残り
- 手回しの棒(後面板の中央、高さ 0.865 m)と回す人の姿はない。
