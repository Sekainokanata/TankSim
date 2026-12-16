# tiger131-sim

Tiger 131 を基準にした戦車シミュレーション。

## 構成
- `cad/` 部品形状を Python (build123d) で生成する。寸法はすべて `cad/params/*.yaml` にあり、各値に出典と確度 (confirmed / conflict / estimated) を付けている。
- `sound/` エンジン音(排気音)の物理モデル。オフライン版(Python)と UE 版(C++)。詳しくは `sound/README.md`。
- 次の段階: Blender で組立・UV・材質・LOD、Unreal Engine で読み込みと物理。

## CAD の実行
```
cd cad
pip install -r requirements.txt
python build.py out
```
`out/` に部品ごとの STEP・GLB・プレビュー PNG と、質量と寸法の出典をまとめた `report.md` ができる。

## 現在の部品(走行装置の試作)
起動輪、履帯リンク、転輪(初期型ゴムタイヤ)、サスペンションアーム、トーションバー。
