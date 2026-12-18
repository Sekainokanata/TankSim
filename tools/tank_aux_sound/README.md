# tank_aux_sound(補機の音、クラウド版)

設計書 6章の補機の音の Python オフライン版です。UE への移植の仕様は `INTERFACE.md`、作業の記録と数値の根拠は `作業メモ_2026-12-16_補機.md`。

```
params/auxiliary.yaml          数値(value / unit / status / source)。status = estimated / provisional / doc
auxsound/params.py       yaml の読み込み
auxsound/dsp.py          1/3 オクターブのノイズ帯、パルス、フィルタ
auxsound/modal.py        モーダル合成(駆動系の modal.py を写し、リングのモードを追加)
auxsound/fan.py          冷却ファン 4 基と滑り継手、ファン駆動の変速機
auxsound/turret.py       砲塔旋回(油圧・手動)の機構と音
auxsound/generator.py    発電機
auxsound/smoke_fan.py    砲塔の排煙装置(電動の換気扇、2026-12-18)
auxsound/load.py         エンジンへの負荷(冷却ファンと発電機の軸動力、2026-12-18)
auxsound/render.py       試聴用の配置と書き出し(UE には移植しない)
estimate/fan_operating_point.py   ファンの動作点の見積り(流量・圧力・動力・音響パワー)
scenarios.py             試聴 WAV を out/ に書き出す
```

実行: `python3 scenarios.py`(numpy, scipy, numba, pyyaml。1 コアで約 45 秒)。
別のフォルダから実行してください(`python3 /path/to/tank_aux_sound/scenarios.py`)。共有フォルダの中で実行すると numba のエラー表示が失敗することがありました。
