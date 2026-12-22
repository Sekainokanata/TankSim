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

## HL 230 エンジン
- `python build_engine.py out` クランク機構(クランク軸、連桿、ピストン)。寸法は `params/engine.yaml`。
- `python build_engine_body.py out` エンジン本体(クランクケース・シリンダー、ライナー、主軸受、ヘッド、カム軸、弁とロッカー、歯車列、はずみ車、ダンパー、吸排気マニホールド)。寸法は `params/engine_body.yaml`。圧縮比と 720° ぶんの部品の重なりも検査し、`out/engine_body/report.md` に書く。
- どちらも同じ座標系で、`assembly_*.json` の行列をそのまま重ねられる。弁の開きとロッカーの角度は `valve_train.csv`。
