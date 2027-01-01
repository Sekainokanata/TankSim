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

## 最初の起動だけのこと
パッケージ後の最初の起動では、グラフィックスのドライバーが遊んでいる間もシェーダーを作り続ける。UE は、まだできていない物を描かずに飛ばす([UE の説明](https://dev.epicgames.com/documentation/en-us/unreal-engine/pso-precaching-for-unreal-engine)、`r.PSOPrecache.ProxyCreationDelayStrategy` の既定)。2026-12-31 の最初の起動で主砲と機銃の煙が出なかったのは、このためと見ている(推測)。その起動だけ、窓を閉じてからプログラムが終わるまで 30.6 秒待っていて(ほかの起動は約 1 秒)、起動の 65 秒後にもまだ作っていたと読める。

- 残りの数を画面に白い字で出し、ログにも 10 秒ごとに書く(`TankStandalone.cpp` の `Prepared`)。0 になれば消え、`all shaders are ready` と書く。`6f4a70f` のパッケージに入っているが、ドライバーが前の版の分を覚えていたため、この表示が出る場面はまだ見ていない。
- 煙の材質は、始めから準備されるようにした(`803f453`)。そのパッケージの最初の起動では、窓が出て 7 秒後から煙が出た(準備が何もない状態では未確認)。
- 2 回目からは、ドライバーが覚えているので出ないはず。ドライバーを更新したときと、材質を変えて作り直したときは、また出ることがある。

## 同じ条件で fps を測る
`-TankBench` を付けると、シェーダーがそろうのを待ち(最長 5 分、待った時間は json の `waited_for_shaders_s`)、さらに 20 秒待ち、停車で 20 秒、アクセル全開の直進で 60 秒を測り、`Saved/Bench/<レベル>.json` に書いて終わる。キーもマウスも使わない。

```
game\Windows\TankSim.exe /Game/TankSim/Maps/Tunisia -TankBench -TankBenchOut=<ファイル> -windowed -ResX=2035 -ResY=711
UnrealEditor.exe TankSim.uproject /Game/TankSim/Maps/Tunisia -game -TankBench -windowed -ResX=2035 -ResY=711
```

`over_100_ms` が 0 なら、起動後の停止も含めて長い停止はない。

## 何が重いかを測る
`-TankTry=<ファイル>` を付けると、停車のまま、ファイルに書いた描画の設定を 1 つずつ切り替え、その前後の「何も変えない」測定と比べる(1 つ約 20 秒)。1 つ終わるごとに、内訳(CSV)、画像、`tries.jsonl` の 1 行を残すので、途中で終えても、そこまでは使える。設定は保存しない。書いた先に前の測定があると、何もせずに終わる。

```
game\Windows\TankSim.exe /Game/TankSim/Maps/Tunisia -TankTry=D:\TankSim\sim\standalone\try_tunisia.txt -TankTryOut=<新しいフォルダ> -windowed -ResX=2035 -ResY=711
game\Windows\TankSim.exe /Game/TankSim/Maps/Tiger131 -TankTry=D:\TankSim\sim\standalone\try_nothing.txt -TankTryOut=<新しいフォルダ> -windowed -ResX=2035 -ResY=711
python sim/standalone/parts.py <フォルダ>
```

`input_s_ago` は、最後にマウスかキーボードが使われてからの秒数。小さければ、だれかが使っていたので、その測定は比べない。

## UE で確かめること(1〜6 とも見た。結果は `docs/batch_2026-12-31.md`)
エンジンは PC の `D:\Epic Games\UE_5.9`。C++ は通常ビルド(新しいフォルダ `Standalone/`)。lib、材質、レベルの作り直しは不要。

1. **止まらないこと**: UE を起動し直し、Tunisia を再生して 2 分走る(前は 30〜60 秒で出た)。ログに `IsEvicted` と `Handled ensure` がなく、いちばん長い 1 フレームが 100 ms 未満。
2. **置き場の量**: 走行中に `stat RayTracingGeometry` を見て、常駐している量と置き場の大きさを書く。1,024 MB に近ければ知らせる。
3. **見た目**: わだちの上の車両を、横の低い所と車体の下が見える所から、直す前(`61ba3ac` の画像か、`r.RayTracing.ResidentGeometryMemoryPoolSizeInMB` 以外は同じ場所)と比べる。地面と車体の下の明るさが同じか、違えばどちらが自然か。`r.Lumen.HardwareRayTracing` の値も書く。
4. **エディタ内の fps**: 前と同じ場所(Tiger131 停車 75.9、Tunisia 停車 64.9、走行 60)。
5. **単独で動く形**: `UE\package.ps1`。空きは 30 GB あれば足りる見込み(D は 282 GB)。初めはシェーダーを作るので長くかかる。できたら次を見る。
   - `Tunisia.bat` と `Tiger131.bat` で開く。音、主砲の煙、わだちと跡、草、照準器(`C`)、画面の黄色い文字が、エディタの再生と同じに出る。灰色の格子の材質がない。`F6` と `Esc` が効く。
   - ログ(`game/Windows/TankSim/Saved/Logs/`)に `cannot read`、`is missing`、`not started`、`Failed to load` がない。
6. **単独の fps**: 上の `-TankBench` を、パッケージ版と `-game` の両方で、Tunisia と Tiger131 に 1 回ずつ(計 4 回、1 回約 2 分)。結果の json は `sim/standalone/ue_2026-12-31/` へ。PC を使っていない間に測る。
