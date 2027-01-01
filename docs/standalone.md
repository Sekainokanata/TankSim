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

ゲームはスクリーンセーバーを止めるため、起動から約 50 秒ごとに動かないマウスの入力を自分で送る(エンジンの `PreventScreenSaver`)。だから `input_s_ago` は
人が触らなくても、最初の 1 回の後は 50 を超えず、小さい値がそれだけで「使用中」を意味しない。

ファイルの中の `view <名前> <前 m> <右 m> <地面からの高さ m> <向き> <上下>` は、そこから後のカメラを、いつものカメラからの位置で動かす。走行中の見え方は、`-TankBench` に `-TankBenchPictures`(12 秒ごとの画像)を付けて見る。設定は `-ExecCmds="r.A 1,r.B 2"` で始めから入れられるので、作り直さずに前後を比べられる。

### 測った結果(2027-01-01、`f32c313` のパッケージ、2035×711、停車、操作なし)
数値は `sim/standalone/ue_2027-01-01/`、画像は `docs/images/standalone_2027-01-01/`(元の大きさの jpg。png と CSV は PC)。

Tunisia は何も変えない 16 回が 78.9〜79.5 fps(12.6 ms、GPU 10.3 ms)、Tiger131 は 126.3 fps(7.9 ms、GPU 3.8 ms)。前後の 2 回の差は 0.06 ms 以下。

| 設定 | 減るフレーム時間 | GPU | 画像 |
|---|---|---|---|
| no motion of what bends | 0.38 ms | 0.34 | 差は見えない |
| no async compute | 0.36 | -0.37 | 差は見えない |
| no occlusion queries | 0.16 | 0.09 | 差は見えない |
| no queries within plants | 0.14 | 0.07 | 差は見えない |
| no distance fields、no motion of plants、plants culled whole、cloud shadow half size | ±0.05 | 0〜0.06 | 差は見えない |
| no grass for the rays | 0.02 | 0.03 | 差は見えない。**設定が入らなかった**(もとから 0) |
| hzb in place of queries | -0.24(遅くなる) | 0.00 | 差は見えない |
| no plants | 2.78 | 3.12 | 変わる |
| no clouds | 1.61 | 1.75 | 変わる(日が差す) |
| no shadows | 1.45 | 1.56 | 差は見えない |
| no landscape | 0.63 | 0.73 | 変わる |
| half the pixels | 0.58 | 0.67 | 細かい所がぼける |

- 「差は見えない」は、何も変えない 2 枚の違い(草の揺れ)より小さい。停車の 1 つの視点だけなので、走行中やほかの視点は見ていない。
- 影を切っても変わらないのは、この視点で日が雲に隠れているから。日が差す所では変わるはず(雲を消した画像には影が出る)。
- 停車のままの 5 分で、砲塔が少しずつ左へ回っていた(00 と 30 の画像で砲口が約 27 画素)。fps には響かない。
- GPU の内訳は出た。大きい順に、影の深さ 2.2、基本の描画 1.8、雲の影 1.4、動きの速さ 1.0 ms。

### 2 回目の測定(2027-01-01 の夕方、`48885b1` のパッケージ、2035×711、**PC 使用中**)
`try_tunisia_2.txt` と、走行も含む `-TankBench`。数値は `sim/standalone/ue_2027-01-01/`(`*_Tunisia_2.*`、`bench_*.json`)、画像は `docs/images/standalone_2027-01-01/2_*.jpg`。

**条件と、信じられる差**
- Chrome で YouTube を開いたまま測った。ビデオ用の回路が約 9 % 動いていたので、動画は流れていたと見ている(音は既定の出力では 0 だった)。Chrome の CPU は 1 コアの 2〜4 割。1 つずつの測定の途中に、マウスかキーボードの操作も入った。
- 1 つずつの測定の約 8 割と、走行も含む最初の 4 回では、ゲームの窓は後ろ(前は Chrome)。Tiger131 の 2 回目は前。
- いつもの視点の基準 14 回は GPU 10.55〜10.65 ms、フレーム 13.35〜14.66 ms(中央値 13.47)。1 回目の測定(GPU 10.3、フレーム 12.6)より遅いので、**1 回目の数値とは比べない**。
- **GPU は 0.1 ms の差まで信じられる。フレーム時間は、前後の基準の差(spread)が 0.15 ms 以下の行だけ、0.15〜0.2 ms まで**。spread の大きい行は読めない。
- 走行も含む測定は 1 回ずつなので、フレーム時間は 0.6 ms 以下の差を信じない(Tiger131 を 2 回ずつ測ったときのばらつき)。

**1 つずつ(停車)**

| 設定 | フレーム | GPU | 画像 |
|---|---|---|---|
| shadows sway until 15 m、shadows do not sway | ±0.1 | 0.00、-0.03 | **NOT SET。この名前の設定は UE 5.9 にない** |
| no plants in coarse pages | 読めない(spread 1.08) | -0.01 | 差は見えない |
| cloud shadow 32 steps | 読めない(spread 1.17) | 0.00 | 差は見えない |
| cloud shadow 12 steps | 約 0.4(基準の中央値と比べて) | 0.37 | 差は見えない |
| cloud shadow 512 | 約 0.4(同上) | 0.84 | 差は見えない |
| **ground not for the rays** | **0.76** | **0.71** | 戦車の後ろの地面がわずかに暗い(255 段階で最大 7) |
| instances not for the rays | 0.13 | 0.09 | 戦車の後ろの下がわずかに明るい(最大 11) |
| together | 0.11 | 0.07 | 差は見えない |
| together and no motion | 0.53 | 0.45 | 差は見えない |
| together, no motion, no async | 0.93 | 0.08 | 差は見えない |
| 低い視点: together and no motion | 0.38 | 0.38 | 差は見えない |
| 高い視点: together and no motion | 0.27 | 0.28 | 差は見えない |
| 高い視点: cloud shadow 12 steps、512 | 差なし | 0.20、0.81 | 遠くの地面の雲の影にも差は見えない |
| 日が差す(雲なし)視点での together and no motion(低い視点、`sun` との差) | 約 0.26 | 0.31 | 草の影の形も濃さも同じ |

- 「差は見えない」は、画像全体の差が、何も変えない 2 枚の差と同じくらいの大きさ(1.1〜2.4 段階)という意味。目で並べて見たのは、低い視点のまとめ、日の差す 2 組、高い視点の 512、`ground` と `instances`、走行の前後。
- まとめの効きは、ほとんどが「no motion」(`r.Velocity.EnableVertexDeformation 0`)。動きの速さの描画が 0.95 ms 減り、その代わりに Prepass が 0.70 ms 増える。ほかの 3 つは合わせて 0.1 ms。
- `MaxMaterialPositionInvalidationRange` はエンジンのソースにもない。草の影の揺れを近くだけにするなら、草の側に揺れを止める距離(`WorldPositionOffsetDisableDistance`)を入れて作り直すことになる。今は入れていない。

**走行も含む(before はそのまま、after は together and no motion)**

| レベル | 停車 | 全開の直進 60 秒 | GPU(停車 / 走行) |
|---|---|---|---|
| Tunisia before | 13.51 ms(74.0 fps) | 14.17 ms(70.6 fps) | 10.57 / 11.13 |
| Tunisia after | 13.01 ms(76.9 fps) | 14.18 ms(70.5 fps) | 10.13 / 10.98 |
| Tiger131 before(1、2 回目) | 8.12、8.21 ms | 9.19、9.47 ms | 3.92、3.93 / 4.02、4.03 |
| Tiger131 after(1、2 回目) | 8.62、8.45 ms | 9.82、9.34 ms | 3.93、3.94 / 4.04、4.02 |

- **Tunisia の走行では速くならなかった**(GPU は 0.15 ms 減ったが、フレームは同じ)。Tiger131 の停車は 2 回とも 0.2〜0.5 ms 遅い。走行は読めない。
- 100 ms を超えるコマは、始まりの 1 回と、12 秒ごとに画像を撮った所だけ。
- 走行中の画像(停車、24 秒後、48 秒後)では、草にも戦車の縁にもにじみは見えない。ただし Tunisia では走るにつれて前後の位置がずれるので、48 秒後は同じ場所の比較ではない。影の揺れ方のような動きは、静止画では見ていない。

**考え**: このまとめは、走行中に効かないので設定に入れる理由が弱い。次に試すなら `ground not for the rays` と `cloud shadow 512`(停車の GPU で 0.71 と 0.84 ms)を、走行も含めて測るのがよい。設定(ini)は変えていない。

新しいパッケージは、起動、走行、後退、主砲、同軸機銃、`V`、`F6` でのレベルの切り替え、`Esc` での終了まで普通に動き、ログにエラーはなかった。

### 減らしたもの(3 回目で確かめる)
- **雲の影**(`WindowsEngine.ini`): 影の地図を 1,024 から 512 に。1 点が約 90 m から 180 m。2 回目の測定で GPU が 0.8 ms 減り、近くからも高い所からも差は見えなかった。
- **地面の、光線用の形**(`WindowsEngine.ini`): UE は地面の細かさがほんの少し変わるたびに形を作り直す(しきい値の既定が 0)。カメラが車体と一緒に揺れるので毎コマ作り直していると見ている(推測)。0.1 段変わるまで待つ。地面は光線に残すので、明るさは変わらないはず。
- **石**(`ue_tunisia.stones()`): 写真から作った石は 1 個 500〜2,500 三角形のまま 70〜400 m 先まで描いていた。遠くでは粗い形に替え、風で動かない石の影は毎コマ描き直さない。
- まだ決めていないもの: 草の影を風で揺らさない(速くなる分を測ってから)。

**測る前に UE 5.9 のソースとエディタで確かめたこと**(2027-01-01)
- `r.VolumetricCloud.ShadowMap.MaxResolution` は既定 2,048。実際の大きさは min(512 × 太陽の `cloud_shadow_map_resolution_scale` 2.0, この値)なので、前は 1,024、今は 512。「前」に戻すには 2048 でよい。
- `r.RayTracing.Geometry.Landscape.FractionalLODUpdateThreshold` はある(既定 0)。作り直す条件は `LandscapeRender.cpp` の 3,119〜3,141 行で、次のどれか: 細かさの段が変わった、高さの絵の段が変わった、細かさの差がしきい値を超えた、
  **段が `LODsUpdateEveryFrame`(既定 0)以下**。だから、カメラの近くのいちばん細かい段(0)は、しきい値に関係なく毎コマ作り直す。それも止めるのは `LODsUpdateEveryFrame -1`。try_tunisia_3 に 1 行足した(ini には入れていない)。
- `DetectTextureStreaming` は既定が 0 で、0 にしても何も変わらないので、try_tunisia_3 から外した。ほかの設定の名前は全部ソースにある。
- **`foliage.ForceLOD 0` は「前の石」にならない**。LOD を固定すると、見えなくなる距離も効かなくなり、畑の作物が遠くまで濃く描かれる(下の画像の 3 段目)。`r.ForceLOD 0` は地面の細かさも変える。代わりに `foliage.LODDistanceScale 100` を使う。
  2 段以上の形を持つのは石だけなので、変わるのは石だけ。
- 走行の比較の「前」は `-ExecCmds="r.VolumetricCloud.ShadowMap.MaxResolution 2048,r.RayTracing.Geometry.Landscape.FractionalLODUpdateThreshold 0,foliage.LODDistanceScale 100"`。石の影を残す設定だけは、これでは戻らない(`-TankTry` の `plants.shadow stone auto` では戻る)。
- 石の三角形: `stone_0`〜`2` は 500 / 124 / 64、`stone_3`、`4` は 2,500 / 500 / 124 / 64。いちばん粗い段は、頼んだ 40 前後でなく 64 で止まる。`stone_1` は土の粒にも使っている。
- 石の見た目: 日の差す 4 つの視点(高さ 1.7〜8 m、2035×711)で、元の形だけの場合と並べた。画像の差は、何も変えない 2 枚の差(草の揺れ)と 0.1〜0.3 段階しか違わず、形が切り替わる所も分からない。
  静止画で見たので、走っているときに切り替わる瞬間は見ていない。

![上から、元の形の石、粗い形の石、foliage.ForceLOD 0](images/standalone_2027-01-01/stones_full_coarser_forcelod.jpg)

`-TankBenchParts` を `-TankBench` に付けると、走行の内訳も `<ファイル>_drive.csv` に残す。`parts.py <a>.csv <b>.csv` で並べて見る。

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
