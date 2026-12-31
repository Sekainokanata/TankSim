# 単独で動く形と、起動後の停止(2026-12-31)

## 起動後に 1 回だけ止まる原因
UE の起動ごとに 1 回、1.27〜2.17 秒止まっていた(12-30〜31 のログ 4 本すべてに同じ記録)。

1. わだちの細かい地面(4 m のタイル、`TigerSoil.cpp`)は、レイトレーシング用の形も持っていた。
2. UE は、レイトレーシング用の形の置き場(既定 400 MB)があふれると、使っていない形から捨てる。遠くに残ったタイルがその対象になる。
3. 捨てたタイルがまた要るとき、UE は警告(`RayTracing.cpp` 1106 行、`!Geometry->IsEvicted()`)を出し、その報告書を作る。止まる時間のほぼ全部がこの報告書(`SendNewReport`)。報告は起動ごとに 1 回なので、止まるのも 1 回だけ。

置き場があふれていたことは、UE のソースからの推定。

## 直し
- タイルをレイトレーシングから外した(`NewMesh(false)`)。画面に見える地面は同じ。照り返しの計算では、光線はタイルの代わりに下の地形(試験場では下げた床)に当たる。
- 置き場を 1,024 MB にした(`Config/Windows/WindowsEngine.ini`)。

## 単独で動く形
| すること | 方法 |
|---|---|
| 作る | エディタを閉じ、`powershell -ExecutionPolicy Bypass -File UE\package.ps1`。先に tanksnd の lib、`data/interior`、エディタの C++ が同じコミットでできていること |
| 出力 | `game/Windows/`(git には入れない) |
| 始める | `Tunisia.bat` か `Tiger131.bat`。`TankSim.exe` は Tunisia を開く |
| キー | `F6` もう一方のレベルへ、`Esc` 終わる。ほかは `docs/controls.md` と同じ |

- Development 版で作る。Shipping 版では画面の黄色い文字が出ない。
- アセットでないファイルは `TankSim.Build.cs` が入れる: `tiger131_rig.json`、`crew.txt`、`shots.txt`、`tunisia_soil.r8`、音のデータ(プログラムの横の `tanksnd/`)。新しいファイルを C++ で読むようにしたら、そこにも足す。
- 名前で読むアセットは `DefaultGame.ini` の `DirectoriesToAlwaysCook` に入っているフォルダに置く。

## 同じ条件で fps を測る
`-TankBench` を付けると、20 秒待ち、停車で 20 秒、アクセル全開の直進で 60 秒を測り、`Saved/Bench/<レベル>.json` に書いて終わる。キーもマウスも使わない。

```
game\Windows\TankSim.exe /Game/TankSim/Maps/Tunisia -TankBench -TankBenchOut=<ファイル> -windowed -ResX=2035 -ResY=711
UnrealEditor.exe TankSim.uproject /Game/TankSim/Maps/Tunisia -game -TankBench -windowed -ResX=2035 -ResY=711
```

`over_100_ms` が 0 なら、起動後の停止も含めて長い停止はない。
