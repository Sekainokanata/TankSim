# ティーガーI 史実技術調査報告書

> この Markdown は Claude Docs の原本(https://claude.ai/artifact/RhWn6kRyQyYkNGdGV4sfEF、改訂 17)の写しです。原本を更新したら、この写しも同じ内容に更新します。

Dec 13, 2026

## 本書の目的と確度の表記

本書は、ティーガーI(Pz.Kpfw. VI Tiger Ausf. E、Sd.Kfz. 181)を機械構造の3Dモデル化と空気・音の物理シミュレーションで再現するための基礎資料です。寸法・重量・材質・装甲・機構の動作原理・回転数と出力・ギア比・吸排気・音響に関わる数値を、出典付きで集めています。

各数値には次の確度を付けます。

- **\[確定\]** 一次資料(当時のマニュアル D656/xx、Fibel、英米の鹵獲車両報告)または複数の信頼できる二次資料が一致するもの
- **\[差異\]** 資料ごとに値が異なるもの。両方の値と出典を併記
- **\[推測\]** 資料から計算・推定した値。計算根拠を併記

シミュレーション実装で最終的に頼るべきなのは、現存車両の実測(特に Tiger 131)と一次資料です。本書の数値は出発点として使い、13章の入手先で裏取りしてください。

## 1. 開発史と生産概要

ティーガーIはヘンシェル社(カッセル)が1942年8月から1944年8月まで約1,350両を生産した重戦車で、砲塔はクルップ社の設計です。生産数は資料により1,347両(Jentz)、1,349両(受領数)、1,355両の3通りがあります **\[差異\]**。

| 時期 | 出来事 | 出典 |
| --- | --- | --- |
| 1937年〜1941年 | ヘンシェルが DW1/DW2(突破戦車)、VK30.01(H)、VK36.01(H) と重戦車の試作を重ねる | [Spielberger](https://archive.org/stream/TIGERI/TIGER%20I_djvu.txt) |
| 1941年5月26日 | ヘンシェルとポルシェに45t級重戦車の設計を要求。期限1942年6月 | [Wikipedia](https://en.wikipedia.org/wiki/Tiger_I) |
| 1942年4月20日 | VK45.01(H) と VK45.01(P) をラステンブルクでヒトラーに披露 | [Wikipedia](https://en.wikipedia.org/wiki/Tiger_I) |
| 1942年8月 | 量産開始(1号車は8月4日完成)。ポルシェ案は銅を大量に使う電気駆動が不利となり不採用 | [Wikipedia](https://en.wikipedia.org/wiki/Tiger_I) |
| 1942年8月末〜9月 | s.Pz.Abt.502 がレニングラード近郊ムガで初陣 | [Wikipedia](https://en.wikipedia.org/wiki/Tiger_I) |
| 1943年5月 | 251両目(車台番号 250251)から HL230 P45 エンジンへ切替 | [Hamby](https://www.alanhamby.com/technical.shtml) |
| 1944年4月 | 月産最大104両 | [Wikipedia](https://en.wikipedia.org/wiki/Tiger_I) |
| 1944年8月 | 生産終了。ティーガーIIへ移行(同年1月から並行生産) | [Wikipedia](https://en.wikipedia.org/wiki/Tiger_I) |

- **年別生産数**: 1942年 79両、1943年 647両、1944年 623両、計1,349両([Panzerworld](https://panzerworld.com/pz-kpfw-tiger-ausf-e)、原典は Jentz & Doyle)。
- **車台番号**: 250001〜251346([Hamby](https://www.alanhamby.com/technical.shtml))。改修時期を車台番号で追えるため、モデルの「どの個体か」を決める基準になります。
- **単価**: 250,700RM(兵器のみ)、290,375RM、Tigerfibel では 800,000RM と資料により大きく異なります **\[差異\]**。
- **配備部隊**: 陸軍の重戦車大隊 s.Pz.Abt.501〜510、武装SSの s.SS-Pz.Abt.101〜103、グロースドイッチュラント師団など。

## 2. 主要諸元

戦闘重量は約57t、全長8.45m(砲含む)、全幅3.705〜3.72m(戦闘用履帯)、全高約2.9〜3.0mで、乗員は5名(車長・砲手・装填手・操縦手・無線手兼前方機銃手)です。

| 項目 | 値 | 確度・出典 |
| --- | --- | --- |
| 戦闘重量 | 57,000〜57,250 kg | \[確定\] [Panzerworld](https://panzerworld.com/pz-kpfw-tiger-ausf-e)、[Hamby](https://www.alanhamby.com/technical.shtml) |
| 輸送重量(輸送用履帯) | 52,250 kg | [Hamby](https://www.alanhamby.com/technical.shtml) |
| 全長(砲含む / 車体のみ) | 8,450 mm / 6,316 mm | \[確定\] |
| 全幅(戦闘用 / 輸送用履帯) | 3,705〜3,720 mm / 3,140 mm | \[差異\] Wikipedia は 3,560 mm |
| 全高 | 2,885〜3,000 mm | \[差異\] キューポラ形状(初期の高いもの/後期の低いもの)で変わる |
| 車体高 | 1,780 mm | [Hamby](https://www.alanhamby.com/technical.shtml) |
| 射線高 | 2,195 mm | \[確定\] |
| 最低地上高 | 470 mm | \[確定\] |
| 接地長 | 3,605 mm | [Hamby](https://www.alanhamby.com/technical.shtml) |
| 接地圧(戦闘用 / 輸送用) | 1.04〜1.09 kg/cm² / 1.43 kg/cm² | \[差異\] |
| 最高速度 | 45.4 km/h(8速、3,000 rpm 時の計算値) | \[確定\] 実用上は回転数制限で約38〜40 km/h |
| 路上巡航 / 不整地 | 20 km/h / 15〜20 km/h | [Panzerworld](https://panzerworld.com/pz-kpfw-tiger-ausf-e) |
| 燃料搭載量 | 534〜569 L(4タンク) | \[差異\] Spielberger 534 L、Panzerworld 540 L、Hamby 569 L |
| 燃費(路上 / 不整地) | 4.32 L/km / 6.75 L/km | \[確定\] |
| 航続距離(路上 / 不整地) | 125 km / 80 km(195 km とする資料もある) | \[差異\] |
| 登坂能力 | 35° | \[確定\] |
| 超壕幅 | 2.3〜2.5 m | \[差異\] |
| 超堤高 | 0.79〜0.8 m | \[確定\] |
| 渡渉深度(通常 / 潜水装備) | 1.6 m / 約4 m(資料により 5 m) | \[差異\] 潜水装備は初期495両のみ |
| 出力重量比 | 約12.3 PS/t(HL230) | \[推測\] 700 PS ÷ 57 t |
| 搭載弾数 | 主砲92発、機銃4,500〜4,800発 | \[差異\] |

寸法の一次資料は、マニュアル D 656/21「Panzerkampfwagen Tiger Ausf. E」と、ヘンシェルの図面(例: J3154、3306)です([tiger1.info](https://tiger1.info/EN/Hull-dimensions.html))。

## 3. 装甲(厚さ・角度・材質・構造)

ティーガーIの装甲はほぼ垂直の均質圧延鋼板で、正面20〜25°以内の傾斜と100mmの厚さで防御しています。角度はすべて「垂直からの傾き」で表記します。

| 部位 | 厚さ(設計値) | 垂直からの角度 | 備考 |
| --- | --- | --- | --- |
| 砲防盾(マントレット) | 120 mm(場所により 90〜200 mm) | 曲面 | 鋳造ではなく曲げ加工した圧延板。砲身周りは砲塔前面板と重なり厚い \[差異\] |
| 砲塔前面 | 100 mm | 8〜10° | 防盾の裏にある |
| 砲塔側面・後面 | 80 mm | 0° | 馬蹄形に曲げた1枚板 |
| 砲塔天板 | 25 mm → 40 mm | 81〜90° | 1944年3月から40 mm |
| 車長キューポラ | 80 mm(円筒部) | 0° | 初期のドラム型と後期のペリスコープ型で形状が異なる |
| 車体上部前面(操縦手前) | 100 mm | 9〜10° | 操縦手視察窓と前方機銃はボルトとキーで固定 |
| グラシス(上下前面板の間の短い板) | 60 mm | 80〜81° | ほぼ水平 |
| 車体下部前面(ノーズ) | 100 mm | 24〜25° |  |
| 車体上部側面(スポンソン) | 80 mm | 0° |  |
| 車体下部側面 | 60 mm | 0° | 転輪の裏側 |
| 車体後面 | 80 mm | 8〜9° |  |
| 車体上面 / 底面 | 25 mm / 25 mm | 90° |  |

出典: [Jentz系の整理(Prado)](https://id3486.securedata.net/fprado/armorsite/tiger1.htm)、[Hamby](https://www.alanhamby.com/technical.shtml)、[Wikipedia](https://en.wikipedia.org/wiki/Tiger_I)、[War Thunder 旧wiki](https://old-wiki.warthunder.com/Tiger_H1)。

- **実測との差**: War Thunder は 102 mm / 82 mm / 62 mm / 26 mm と設計値より1〜2 mm厚い値を使っています。tiger1.info の調査でも実車の装甲板は「1〜2 mm 厚い」とされ、製造公差と考えられます **\[差異\]**。
- **材質**: 均質圧延鋼板(RHA)。硬度は約255〜280 ブリネル([Prado](https://id3486.securedata.net/fprado/armorsite/tiger1.htm))。Hamby は「ニッケル鋼」と書きますが、当時のドイツ装甲はニッケル不足からクロム・モリブデン鋼が主流でした。ティーガーI固有の成分分析値は未確認です **\[要確認\]**。米ウォータータウン工廠の冶金報告群が DTIC で公開されており(例: III号戦車の装甲は C 0.55% / Cr 1.63% / Mo 0.35% / Ni 0%、[ADA954197](https://apps.dtic.mil/sti/pdfs/ADA954197.pdf))、ティーガーの報告もここで探すのが有望です。
- **組立構造**: 装甲板は溶接に加え、板同士の「かみ合わせ(インターロック)」で組まれています。前面板のタブが側面板の楕円スロットに差し込まれ、タブは板厚より10 mm薄い(100 mm板なら90 mm)。天板と底板(25 mm)は側面板の切り欠きに載り、天板は側面板に20 mm重なります。スポンソン下面には溶接・リベット・ボルト併用のフランジ鉄があります([tiger1.info: Welding of the hull plates](https://tiger1.info/EN/Welded-hull-plates.html))。モデルではこの継ぎ目の形も再現対象になります。
- **推奨角度**: 車体を敵に対し30〜45°斜めに向ける「マールツァイト(食事時)」の姿勢が Tigerfibel で推奨されていました([Wikipedia](https://en.wikipedia.org/wiki/Tiger_I))。

## 4. エンジン(HL210 P45 / HL230 P45)と冷却・吸排気

初期250両はマイバッハ HL210 P45(21 L、650 PS)、車台番号 250251(1943年5月)以降は HL230 P45(23 L、700 PS)を積んだ、60° V型12気筒の水冷ガソリンエンジンです。後部中央のエンジン室に縦置きされ、プロペラシャフトで車体前部の変速機へ動力を伝えます。

| 項目 | HL210 P45 | HL230 P45 | 確度・出典 |
| --- | --- | --- | --- |
| 形式 | 60° V12、水冷、4サイクル、自然吸気 | 同左 | \[確定\] |
| ボア × ストローク | 125 × 145 mm | 130 × 145 mm | \[確定\] [Wikipedia HL230](https://wikiwand.com/en/Maybach_HL230)、[NamuWiki](https://en.namu.wiki/w/%EB%A7%88%EC%9D%B4%EB%B0%94%ED%9D%90%20HL230) |
| 排気量 | 21.33〜21.35 L | 23.095 L | \[確定\] 計算と一致 |
| 圧縮比 | 不明 | 6.8:1(7.5:1 とする資料も) | \[差異\] Panzerworld 6.8 / NamuWiki 7.5 |
| 最大出力 | 650 PS / 3,000 rpm | 700 PS / 3,000 rpm、600 PS / 2,500 rpm | \[確定\] Spielberger は HL210 を 600〜650 PS とする |
| 最大トルク | 不明 | 1,810 N·m / 2,100 rpm | \[要確認\] NamuWiki のみ |
| クランクケース | アルミ合金 | 鋳鉄 | \[差異\] HL230 のブロックをアルミとする資料もある |
| 動弁機構 | SOHC | SOHC | \[確定\] |
| 潤滑 | ドライサンプ | ドライサンプ | [Spielberger](https://archive.org/stream/TIGERI/TIGER%20I_djvu.txt) |
| 燃料供給 | Solex ダブルキャブレター × 4、Solex 燃料ポンプ × 2 | Solex 52 JFF II D × 4 | \[確定\] |
| 乾燥重量 / 外形 | 不明 | 1,200 kg / 長さ1,000 × 幅1,190 × 高さ1,310 mm | [NamuWiki](https://en.namu.wiki/w/%EB%A7%88%EC%9D%B4%EB%B0%94%ED%9D%90%20HL230) |
| ファン用クラッチ | 外付け(潜水時に切離、防火壁のレバーで操作) | エンジン内蔵 | [tiger1.info](https://tiger1.info/EN/Fan-clutches-for-HL210.html) |

- **回転数の運用**: 設計上の最高は3,000 rpmですが、Tigerfibel は2,600 rpm以下を指示し、1943年11月から遠心式ガバナーで2,500 rpmに制限されました([Wikipedia](https://en.wikipedia.org/wiki/Tiger_I)、[Spielberger](https://archive.org/stream/TIGERI/TIGER%20I_djvu.txt))。後期車の実用最高速度が45 km/hに届かないのはこのためです。
- **空気清浄器**: エンジン上の油浴式エアフィルター。アフリカと南ロシア向けに車体後面の「ファイフェル」乾式プレフィルターが追加され、1944年初めに廃止されました。HL230 はサイクロン式エアフィルター2個です([Prado](https://id3486.securedata.net/fprado/armorsite/tiger1.htm))。
- **燃料系**: 燃料タンク4個、計約534 L。左右のラジエーター室にそれぞれ燃料タンクが同居します。燃料のオクタン価は未確認です(当時のドイツ車両用ガソリンは74程度とされる **\[推測\]**)。
- **冷却系**: ラジエーター2基が左右スポンソン後部に垂直に立ち、各ラジエーターの後ろにファン2基(計4基、アルミ製羽根)があります。ファンはエンジンから専用ギアボックス(2段変速、2枚板クラッチ)で駆動され、吸気と排気はエンジンデッキ上の水平グリルを通ります。右側の大型グリルは過熱時の蒸気逃しです([tiger1.info: Radiators](https://tiger1.info/EN/Radiators.html)、[Fan drive](https://tiger1.info/EN/HL230-fan-drive.html)、[Spielberger](https://archive.org/stream/TIGERI/TIGER%20I_djvu.txt))。ファンの直径・回転数・風量は未確認で、「Kraftfahrgerät Teil 3, Heft 60」等のマニュアルで確認が必要です **\[要確認\]**。
- **排気系**: 左右バンクごとの排気管(外径90 mm)は直径約128 mmの板金シュラウドに包まれ、防火壁側のファンから矩形ダクトで冷気を送って管を冷却していました。排気は車体後面上部の左右一対の縦型マフラーから上向きに出ます([tiger1.info: Engine cooling system](https://tiger1.info/EN/Exhaust-cooling-system.html))。マフラー内部構造と排気管長は未確認で、音響再現には Tiger 131 の実測が必要です **\[要確認\]**。
- **点火順序**: 未確認 **\[要確認\]**。60° V12 は一般にクランク60°ごとの等間隔爆発になるため、音響モデルは等間隔を前提にできます **\[推測\]**。
- **故障傾向**: 初期の HL230 はシリンダーヘッドガスケットや軸受の不具合が多かったとされます。過負荷は過熱や火災の原因になるため、エンジン室には自動消火装置がありました **\[要確認\]**。

## 5. 変速機 OLVAR・操向装置 L600C・最終減速・ブレーキ

動力はエンジン → 主クラッチ → 推進軸(戦闘室床下を前進) → 変速機 OLVAR OG 40 12 16 → 操向装置 L600C → 左右の最終減速機 → 前部起動輪、の順に流れます。変速機と操向装置は操縦手と無線手の間の車体前部に置かれています。

### 5.1 変速機 Maybach OLVAR OG 40 12 16 A

前進8段・後進4段の、油圧で変速操作を行う半自動の常時噛合式変速機です。OLVAR は「油圧制御の予選択式変速機」を意味します。

- **構造**: 中間軸を持たない「シャフトレス」構造で、5組の常時噛合ギア対を隔壁間に個別に軸受し、ドッグクラッチの組み合わせで段を作ります。ギア対を1組増やすごとに組合せが倍になり、4組で前進8段、5組目が後進です([kedoki, ティーガーII用 OG 40 12 16 B の解説](https://kedoki.livejournal.com/127763.html))。ティーガーI用の A型との違いは未確認です **\[推測: 基本構造は同じ\]**。
- **変速操作**: 操縦手が変速レバーを目的の段へ動かすと、油圧が主クラッチを切り、旧段を外し、同期を取って新段を入れ、主クラッチを戻します。同期は「中央シンクロ」が第1ギア対を加速または制動して行い、ドッグ歯は面取りされ、回転差があると押し戻される構造です。前後進切替レバーは別で、こちらはクラッチペダル操作が必要です。後進は1〜4速のみです(同上)。
- **変速比の範囲**: 総変速比幅は約16(1:16)、段間比は1.45〜1.53の等比に近い配列です([Spielberger](https://archive.org/stream/TIGERI/TIGER%20I_djvu.txt)、[kedoki](https://kedoki.livejournal.com/127763.html))。
- **油量**: 変速機と操向装置の共通油量はティーガーIIで38 L。ティーガーIの値は未確認です **\[要確認\]**。
- **主クラッチ**: 乾式多板(Fichtel & Sachs LAG 3/70 H とされる) **\[要確認\]**。

| 段 | 3,000 rpm 時の速度(km/h) | 前段との比 **\[推測: 速度から計算\]** |
| --- | --- | --- |
| 1速 | 2.8 | — |
| 2速 | 4.3 | 1.54 |
| 3速 | 6.2 | 1.44 |
| 4速 | 9.2 | 1.48 |
| 5速 | 14.1 | 1.53 |
| 6速 | 20.9 | 1.48 |
| 7速 | 30.5 | 1.46 |
| 8速 | 45.4 | 1.49 |
| 後進1〜4速 | 2.8 / 4.3 / 6.2 / 9.2 | 前進1〜4速と同じ |

速度の出典は [Hamby](https://www.alanhamby.com/technical.shtml)。8速と1速の比は16.2で、変速比幅16と整合します。各段の総減速比は「エンジン回転数 × 起動輪ピッチ円周 ÷ 車速」で逆算できますが、起動輪の歯数とピッチ円径が未確認のため、本書では数値を出していません **\[要確認\]**。履帯ピッチは130 mmです。

### 5.2 操向装置 Henschel L600C

L600C はイギリスのメリット・ブラウン式を元にヘンシェルが設計した二重差動式(ダブルディファレンシャル)操向装置で、各変速段ごとに2種類の旋回半径を持ちます。

- **原理**: 左右出力軸に遊星歯車を1組ずつ置き、リングギアを変速機出力で、サンギアを操向用の副軸で駆動します。操向時は油圧多板クラッチで副軸を左右逆方向に回し、片側を増速・他方を減速させます。副軸の回転はエンジン回転に比例するため、旋回半径は変速段で決まります([Hitech Creations 掲示板の引用文](https://bbs.hitechcreations.com/smf/index.php/topic,301210.120.html)、原典不明 **\[要確認\]**)。
- **旋回半径**: 8段 × 2 = 16通り。最小3.44 m(1速)、最大165 m([Hamby](https://www.alanhamby.com/technical.shtml)、[Wikipedia](https://en.wikipedia.org/wiki/Tiger_I))。
- **超信地旋回**: 変速機を中立にして操向すると、左右の履帯が逆回転してその場で旋回します。
- **操作系**: 操縦手は油圧サーボ式のハンドル(ステアリングホイール)で操向し、ハンドルが油圧弁を動かします。予備として左右のブレーキを直接引く操向レバーがあります。
- **名称の差異**: Spielberger は試作段階の3半径案(L801 の図注あり)を、変速機の弱点のため2半径にしたと記しています **\[差異\]**。

### 5.3 最終減速機とブレーキ

- **最終減速機(Seitenvorgelege)**: 減速比1:10.75、遊星歯車段を含みます([Spielberger](https://archive.org/stream/TIGERI/TIGER%20I_djvu.txt))。ハウジングは車体外側にあり、45.8°傾いて16〜17本のボルトで固定され、左右共通部品です([tiger1.info](https://tiger1.info/EN/Final-reduction-gearbox.html))。
- **ブレーキ**: Argus 製のディスクブレーキで、設計は Klaue 博士。自己倍力式で、ライニングは鋼片を埋め込んだブナゴムです。当初の油圧作動から機械式作動に変更されました([Spielberger](https://archive.org/stream/TIGERI/TIGER%20I_djvu.txt))。

## 6. 走行装置(転輪・トーションバー・緩衝器・履帯)

片側8本のスイングアームに直径800 mmの転輪を挟み込み式(シャハテルラウフヴェルク)で配置し、前部の起動輪と後部の誘導輪で履帯を回します。上部支持輪はなく、履帯の上側は転輪の上に載って戻ります。

### 6.1 転輪

| 型 | 片側の数 | 構成 | 時期 | 出典 |
| --- | --- | --- | --- | --- |
| ゴムタイヤ付き転輪 | 24個(1アーム3個) | 外側・中・内側の3列が互い違いに重なる。外側列8個は輸送時に外す | 1942年〜1944年1月 | [Tank Museum](https://tankmuseum.org/tiger-wheels/) |
| 鋼製転輪(ゴム内蔵) | 16個(1アーム2個) | 鋼製タイヤを2枚のハブで挟み、ゴムリング2本で緩衝。最外列が不要になり、輸送用履帯でも転輪を外さない | 1944年2月〜(車台番号 250822 から工場装着) | [Tank Museum](https://tankmuseum.org/tiger-wheels/) |

- **寸法**: 直径800 mm。タイヤ幅は 95 mm(Spielberger「800×95 E」)と 75 mm(Hamby)で資料が分かれます **\[差異\]**。
- **互換性**: 2種類の転輪は混用禁止(非常時を除く)。旧型の車両も最後まで残っていました。
- **由来**: ゴムタイヤ転輪は VK36.01 から流用。VK36.01 は片側4列×4個の16個で、ティーガーは各車軸の外側に1個ずつ足して列を増やしました([tiger1.info: Tracks](https://tiger1.info/EN/Tracks.html))。
- **雪と泥**: 重なった転輪の間に泥や氷が詰まり、凍結すると動けなくなる弱点がありました。

### 6.2 トーションバーと緩衝器

| 部品 | 値 | 出典 |
| --- | --- | --- |
| トーションバー本数 | 片側8本、計16本(車体床に横置き) | [tiger1.info](https://tiger1.info/EN/Torsion-bars.html) |
| 直径 | 55 mm(前後端の各1本は58 mm) | 同上 |
| 全長 | 1,890 mm | 同上 |
| スプライン | DIN 5481。固定端 外径80〜85 mm・55歯、自由端 75〜80 mm・51歯 | 同上 |
| 取付角の微調整 | 両端の歯数差で1歯あたり 7.06°−6.545°=0.515° 単位 | 同上 |
| 配置 | 左右でアームが先行/後行に分かれ、棒は左右共通 | 同上 |
| 緩衝器 | HT90 一方向油圧式(下降時のみ減衰)。前後各端のアーム計4か所。行程160 mm、油量1,750 cc、重量23.4 kg。パンターと共通 | [tiger1.info](https://tiger1.info/EN/Shock-absorbers.html) |

アーム長・ストローク量・ばね定数は未確認です **\[要確認\]**。トーションバーの材質と寸法から計算できるので、Tiger 131 の実測値と D 656/21 で補うのが確実です。

### 6.3 履帯

| 項目 | 戦闘用(Marschkette) | 輸送用(Verladekette) | 出典 |
| --- | --- | --- | --- |
| 型式 | Kgs 63/725/130 | Kgs 63/520/130 | [Spielberger](https://archive.org/stream/TIGERI/TIGER%20I_djvu.txt) |
| 幅 | 725 mm | 520 mm | [Tank Museum](https://tankmuseum.org/two-widths-track/) |
| ピッチ | 130 mm | 130 mm | Spielberger |
| 枚数(片側) | 96枚 | 96枚 | [Hamby](https://www.alanhamby.com/technical.shtml) |
| 1枚重量 | 26.76 kg(片側約2,880 kg) | 不明 | Hamby |
| 車幅 | 3,547 mm | 3,142 mm(鉄道限界 3,150 mm 以内) | Tank Museum |

- 戦闘用履帯は非対称形で、当初は左右別部品でしたが、最初の20両の後は左用を両側に使いました。ガイド歯は1枚に2本で、2枚の転輪がそれを挟みます([tiger1.info](https://tiger1.info/EN/Tracks.html))。
- 1943年10月から氷上用スパイク(グローサー)が追加され、車高が15 mm上がりました(同上)。
- 輸送時は外側転輪・サイドスカート・前後フェンダーの一部も外す必要があり、履帯交換は片側約30分とされます([Wikipedia](https://en.wikipedia.org/wiki/Tiger_I))。
- 起動輪の歯数・ピッチ円径と、誘導輪の位置・張力調整機構は未確認です **\[要確認\]**。

## 7. 砲塔と旋回装置

砲塔はクルップ設計で約11 t、80 mm板1枚を馬蹄形に曲げた側面・後面と、100 mmの前面板で構成されます。旋回はエンジン動力の油圧式で、速度はエンジン回転数に比例します。

### 7.1 油圧旋回装置 Boehringer-Sturm L4

| 項目 | 内容 | 確度・出典 |
| --- | --- | --- |
| 動力の流れ | エンジン → 推進軸からの取出し → 縦軸 → 砲塔床の油圧ギアボックス → ピニオン → 車体に固定された内歯リング | [tiger1.info: 油圧ギアボックス](https://tiger1.info/EN/Turret-hydraulic-gearbox.html)、[Traverse gears](https://tiger1.info/EN/Traverse-gears.html) |
| 油圧機構 | 同形のベーン式ポンプとモーターを1つのケースに収める。ポンプのハウジングを左右に偏心させて吐出量と方向を変える(最大偏心約6 mm)。逆止弁と安全弁付き | [tiger1.info](https://tiger1.info/EN/Turret-hydraulic-gearbox.html)。ベーン枚数は推定 |
| 操作 | 砲手の足踏みペダル。前に踏むと左、後ろに踏むと右旋回。ばねで中立に戻る。後に2枚ペダル式、さらに手動レバー付きへ変化 | [tiger1.info: Gunner's pedals](https://tiger1.info/EN/Gunners-pedals.html) |
| 旋回速度 | 低速段 6°/s、高速段 2,000 rpm で 19°/s、3,000 rpm で 36°/s 超。最小 0.1°/s | [Wikipedia](https://en.wikipedia.org/wiki/Tiger_I) |
| 全周旋回時間 | 1,500 rpm で約60秒。資料により25〜60秒 | [Spielberger](https://archive.org/stream/TIGERI/TIGER%20I_djvu.txt)、[Hamby](https://www.alanhamby.com/technical.shtml) \[差異\] |

### 7.2 手動旋回

- 砲手前の水平ハンドルで微調整します。ハンドルはチェーンとスプロケットで二重ウォームギアの1軸を回し、ピニオンがリングを回します。グリップのクラッチを放すと40個の穴のいずれかにロックピンが入ります(部品番号 021 B2766-1、[tiger1.info](https://tiger1.info/EN/Gunners-traverse.html))。
- 車長席にも補助旋回ハンドルがあり、二重ウォームのもう1軸を回します([tiger1.info](https://tiger1.info/EN/Traverse-gears.html))。
- ハンドル1回転あたりの旋回角と、車体傾斜時の手動旋回の重さは未確認です。歯数は図面 2AKF31861U1B11(Turmgehäuse)と「Tiger Turret Manual」に載っています **\[要確認\]**。

### 7.3 砲塔の構造と装備

- **旋回床**: 砲塔から吊られた旋回床(バスケット)に砲手・車長・装填手が乗り、床下を推進軸が通ります。
- **形状**: 砲塔は左右非対称です。車長キューポラは左後方にあり、側面の湾曲も左右で異なります([tiger1.info: Turret asymmetry](https://tiger1.info/EN/Turret-asymmetry.html))。
- **キューポラ**: 初期は5つの視察スリットを持つ背の高いドラム型。1943年7月頃から7個のペリスコープを持つ低い鋳造キューポラへ変更されました([Prado](https://id3486.securedata.net/fprado/armorsite/tiger1.htm))。
- **ハッチ**: 装填手用ハッチは後期に強化され、1944年3月からティーガーII型の装填手ハッチになりました。砲塔右後部に脱出用ハッチがあります。
- **砲塔リング径**: 約1,850 mm とされます **\[要確認\]**。
- **スリップリング**: 車体と砲塔の間で電気(インターコム・射撃回路・照明)を伝えるスリップリング装置があります([tiger1.info: Slip ring transfer unit](https://tiger1.info/EN/Turret-junction.html))。

## 8. 武装(8.8 cm KwK 36 L/56・照準器・副武装)

主砲は高射砲 Flak 36 から派生したクルップ製 8.8 cm KwK 36 L/56 で、電気雷管式の半自動垂直鎖楔式です。

### 8.1 主砲の諸元

| 項目 | 値 | 確度・出典 |
| --- | --- | --- |
| 口径 / 砲身長 | 88 mm / 4,928〜4,930 mm(L/56) | \[確定\] [Wikipedia](https://en.wikipedia.org/wiki/8.8_cm_KwK_36)、[Spielberger](https://archive.org/stream/TIGERI/TIGER%20I_djvu.txt) |
| 砲の重量 | 1,310 kg | Spielberger |
| 閉鎖機 | 半自動垂直鎖楔式、閉鎖環は一辺320 mmの正方形 | Wikipedia |
| 発火 | 電気雷管(Flak は打撃式) | Wikipedia。発射スイッチの位置は未確認 \[要確認\] |
| 俯仰角 | −8〜+15° | \[差異\] Hamby は −6.5〜+17° |
| 発射速度 | 毎分10発、装填6〜16秒 | Wikipedia |
| 砲口制退器 | 二重バッフル式 | 写真から確認可能。寸法は未確認 \[要確認\] |
| 駐退復座機 | 油圧駐退機と気油圧復座機を砲尾両側に配置。駐退長は未確認 | \[要確認\] |
| 平衡機 | 砲塔内のばね式平衡機 | \[要確認\] |
| 最大射程 | 10,500 m | Wikipedia |

### 8.2 弾薬

| 弾種 | 弾重 | 初速 | 備考 |
| --- | --- | --- | --- |
| Pzgr. 39(被帽徹甲弾 APCBC) | 10.2 kg | 773〜780 m/s | 炸薬 59 g、曳光付き |
| Pzgr. 40(硬芯徹甲弾 APCR) | 7.3 kg | 930 m/s | タングステン不足で少数 |
| Gr. 39 HL(成形炸薬弾 HEAT) | 7.65 kg | 600 m/s | 距離に関係なく約90〜110 mm |
| Sprgr. L/4.5(榴弾) | 未確認 | 600〜820 m/s | \[差異\] |

出典: [Wikipedia: 8.8 cm KwK 36](https://en.wikipedia.org/wiki/8.8_cm_KwK_36)、[Prado](https://id3486.securedata.net/fprado/armorsite/tiger1.htm)。搭載数は標準92発、実戦では106〜120発積む例もありました([Hamby](https://www.alanhamby.com/technical.shtml))。

**貫通力(垂直から30°傾いた板、mm)**

| 距離 | Pzgr. 39 | Pzgr. 40 | Gr. 39 HL |
| --- | --- | --- | --- |
| 100 m | 132 | 171 | 90 |
| 500 m | 110 | 156 | 90 |
| 1,000 m | 99 | 138 | 90 |
| 1,500 m | 91 | 123 | 90 |
| 2,000 m | 83 | 110 | 90 |

出典: [Wikipedia](https://en.wikipedia.org/wiki/8.8_cm_KwK_36)。弾道シミュレーションには弾の形状と抗力係数が必要で、当時の射表(Schusstafel)から逆算するのが確実です **\[要確認\]**。

### 8.3 照準器と副武装

| 装備 | 内容 | 出典 |
| --- | --- | --- |
| TZF 9b(〜1944年4月) | 双眼、2.4〜2.5倍、視野26°、距離目盛 4,000 m と 1,200 m(弾種別)、眼幅調整付き | [TM-E 30-451(1945年3月)](https://lonesentry.com/blog/german-tank-and-armored-car-sights.html) |
| TZF 9c(1944年4月〜) | 単眼、2.5倍/5倍切替 | [Prado](https://id3486.securedata.net/fprado/armorsite/tiger1.htm) |
| 同軸機銃 | MG 34。砲手の足踏みペダルで発射 | [tiger1.info](https://tiger1.info/EN/Gunners-pedals.html) |
| 車体前方機銃 | MG 34、球形銃架(Kugelblende)、KZF 2 照準器(1.75〜1.8倍、視野18°、仰角 −10〜+20°、左右15°) | [TM-E 30-451](https://lonesentry.com/blog/german-tank-and-armored-car-sights.html)、[Hamby](https://www.alanhamby.com/technical.shtml) |
| 機銃弾 | 4,500〜4,800発 | \[差異\] |
| 発煙弾発射器 | 砲塔両側に NbK 39(90 mm)3連。初期〜1943年中頃 | \[要確認\] |
| 近接防御兵器 | 砲塔天板の Nahverteidigungswaffe(1944年1〜3月から) | [Prado](https://id3486.securedata.net/fprado/armorsite/tiger1.htm) |
| 対歩兵地雷 | 車体上の S マイン発射器(中期まで) | \[要確認\] |

## 9. 電装・通信・乗員配置・その他装備

車内の電装は12 V系で、始動時のみバッテリーを並列から直列に切り替えます。無線は FuG 5 が標準、指揮戦車は追加無線を積みます。

### 9.1 乗員配置

| 乗員 | 位置 | 主な操作 |
| --- | --- | --- |
| 車長 | 砲塔左後部、キューポラ下 | 視察、指揮、補助旋回ハンドル |
| 砲手 | 砲塔左前部、車長の前 | 照準器、旋回ペダル、手動旋回、主砲トリガー、同軸機銃ペダル |
| 装填手 | 砲塔右側 | 装填、発射安全スイッチ(1発ごとに「装填よし」を送る) |
| 操縦手 | 車体左前部 | 操向ハンドル、変速レバー、ブレーキ、視察窓 |
| 無線手兼前方機銃手 | 車体右前部 | FuG 5、前方 MG 34 |

### 9.2 電装

- **電圧**: 12 V。主砲の発射回路は12 Vで、主バッテリーと予備バッテリーを切替できます([tiger1.info: Firing circuit](https://tiger1.info/EN/Firing%20circuit%20in%20old%20turrets.html))。
- **始動**: エンジン始動時にバッテリーを並列から直列へ切り替えるスイッチがあります([tiger1.info: Engine room equipment](https://tiger1.info/EN/Engine-room-equipment.html))。直列にすると24 Vで電動セルモーターを回すことになります **\[推測\]**。
- **慣性始動機**: 車体後部からクランクを差し込んで手回しで弾み車を回し、レバーでエンジンにつなぎます。HL210 と HL230 でレバー機構が異なります([tiger1.info: Starter clutch](https://tiger1.info/EN/Starter-clutch.html))。Tiger 131 の手回し始動の動画が公開されています。
- **電圧調整器**: HL210 用は1 kW、HL230 用は700 W([tiger1.info](https://tiger1.info/EN/Engine-room-equipment.html))。発電機の型式と容量、バッテリー容量は未確認です **\[要確認\]**。
- **主砲の発射安全装置**: 装填手の電気安全スイッチと、駐退機の油圧が上がったときだけ閉じる油圧スイッチがあり、トリガーを押す間だけ閉回路になります。閉鎖機のスパイクが薬莢の電気雷管に触れて点火します([tiger1.info](https://tiger1.info/EN/Firing%20circuit%20in%20old%20turrets.html))。
- **配電の移設**: 主電源スイッチと電装ハブは1944年2月にエンジン室から戦闘室へ移されました(同上)。

### 9.3 通信

- **無線**: 標準は FuG 5(送受信機、超短波)。小隊長以上は FuG 2 受信機を追加します([Hamby](https://www.alanhamby.com/technical.shtml))。指揮戦車の無線は12章を参照してください。
- **車内通話**: 乗員間はインターコム(Bordsprechanlage)。標準車と指揮車で構成が異なります([tiger1.info: Comms](https://tiger1.info/comms.html))。

### 9.4 潜水渡渉装置ほか

- **潜水装備**: 初期495両は水深約4 mまでの潜水渡渉ができ、シュノーケル、砲塔リングの密封、ファンの切り離し、エンジン室の弁類を備えていました。1943年8月に廃止され、以後の渡渉深度は1.6 m です([Wikipedia](https://en.wikipedia.org/wiki/Tiger_I)、[tiger1.info](https://tiger1.info/EN/Fan-clutches-for-HL210.html))。
- **換気**: 戦闘室の換気と、エンジン室の熱風を乗員室の暖房へ回す「温風切替ハンドル」があります([tiger1.info: Hot air control handle](https://tiger1.info/EN/Hot-air-control-handle.html))。

## 10. 音響・空気シミュレーションに関わる情報

ティーガーIの音は、主にエンジンの爆発と排気、履帯の噛み合いと接地、冷却ファン、駆動系のギア、主砲発射の5系統でできています。史料に音響の測定値はほぼないため、この章の数値は前章までの諸元から物理的に導いた値です **\[推測\]**。実際の音は Tiger 131 の録音で校正する前提です。

### 10.1 音源ごとの基本周波数

| 音源 | 式 | 値の例 | 根拠 |
| --- | --- | --- | --- |
| エンジン爆発(全体) | f = rpm ÷ 60 × 12 ÷ 2 | 2,500 rpm → 250 Hz、3,000 rpm → 300 Hz | 4サイクル V12、2回転で12回爆発 |
| 片側バンクの排気管 | f = rpm ÷ 60 × 3 | 2,500 rpm → 125 Hz | 排気管はバンクごとに左右別(4章)。6気筒分を担う |
| 履帯の接地・起動輪噛合い | f = 車速\[m/s\] ÷ 0.13 m | 10 km/h → 21 Hz、20 km/h → 43 Hz、40 km/h → 85 Hz | 履帯ピッチ130 mm(6章)。米陸軍の測定でも履帯音が最大の周期音源 |
| 転輪の回転 | f = 車速 ÷ (π × 0.8 m) | 20 km/h → 2.2 Hz | 転輪径800 mm |
| 冷却ファン | f = ファン回転数 × 羽根枚数 ÷ 60 | 未確定 | 羽根枚数と変速比が未確認 \[要確認\] |
| 変速機・最終減速機 | f = 軸回転数 × 歯数 ÷ 60 | 未確定 | 歯数が未確認 \[要確認\] |

- **履帯音が主役**: 米陸軍 TARDEC の測定では、履帯の基本周波数とその倍音が最大の周期音で、エンジンの倍音は約300 m以上で大気に吸収される一方、履帯の倍音は遠くまで届きました(M113、[ADA458620](https://apps.dtic.mil/sti/pdfs/ADA458620.pdf))。距離で音色が変わる再現には周波数依存の大気吸収(ISO 9613-1)が必要です。
- **転輪の種類**: ゴムタイヤ転輪と後期の鋼製転輪(内部ゴム緩衝)では、履帯との接触音が変わると考えられます **\[推測\]**。
- **細部**: ドッグクラッチの噛合音、油圧変速の作動音、砲塔旋回ポンプ音、慣性始動機の弾み車音も、実車で聞こえる音源です。

### 10.2 気流(空気)の経路と規模

| 気流 | 経路 | 規模の目安 **\[推測\]** |
| --- | --- | --- |
| エンジン吸気 | エンジンデッキの吸気口 → 油浴式/サイクロン式エアフィルター → キャブレター4基 | 23.1 L × 3,000 rpm ÷ 2 ≈ 0.58 m³/s(充填効率80%で約0.46 m³/s、約0.55 kg/s) |
| 排気 | 左右の排気管(外径90 mm、冷却シュラウド付き) → 後面のマフラー2基 → 上向きに放出 | 約700℃と1本あたり内径約80 mm を仮定すると、全開時の管内流速は毎秒100 m台。始動直後は濃い混合気で黒煙や火烎が出る |
| ラジエーター冷却風 | エンジンデッキ左右の水平グリル → 垂直ラジエーター → ファン4基 → 後部グリルから放出 | 放熱量を最大出力と同程度(約500 kW)、空気の温度上昇を30 Kとすると約17 kg/s(約14 m³/s) |
| 排気管冷却風 | 防火壁側のファン → 矩形ダクト → 排気管シュラウド(径約128 mm) → 後壁のダクト | 未確定 |
| 主砲の発射ガス | 二重バッフル砲口制退器で左右後方へ偏向。弾は初速773 m/s(マッハ約2.3)で衝撃波を伴う | 砲口衝撃波の再現には圧縮性流体の計算が必要 |

気流の形は、グリルとダクトの寸法を Tiger 131 の実測と tiger1.info のダクト記事([Fan ducts](https://tiger1.info/EN/Fan-ducts.html)、[Air ducts for engine](https://tiger1.info/EN/RM-engine-ducts.html))で補う必要があります。

### 10.3 録音と実車の参照先

- **Tiger 131(ボヴィントン戦車博物館)**: 世界で唯一走行可能なティーガーIです。ただし原型の HL210 は展示用に切断され、現在は同館のティーガーIIから移植した HL230 を積んでいます([Wikipedia: Tiger 131](https://en.wikipedia.org/wiki/Tiger_131))。ティーガーII用は HL230 P30 なので、補機類の配置が P45 と異なる可能性があります **\[推測\]**。エンジン室には現代の消火装置も追加されています。
- **走行可能なティーガーII**: ソミュール戦車博物館の車両が唯一で、2025年の TANKFEST で Tiger 131 と並走しました([Tank Museum](https://tankmuseum.org/article/tigers_united))。HL230 の音の比較対象になります。
- **公開動画**: Tiger 131 の手回し始動や走行の動画が博物館公式チャンネル等にあります。ただし動画の音声は圧縮とマイク特性が不明なので、物理モデルの校正には博物館と協力した計測用の録音が望ましいです。
- **参考文献**: 車両音響シグネチャのモデル化については、米陸軍 TARDEC の履帯音測定([ADA458620](https://apps.dtic.mil/sti/pdfs/ADA458620.pdf))、SAE 論文「Analytical Method of Tracked Vehicles Hull Interior Noise Evaluation」([SAE 870998](https://saemobilus.sae.org/papers/analytical-method-tracked-vehicles-hull-interior-noise-evaluation-870998))、NATO RTO-MP-AVT-110 などがあります。

## 11. 生産時期による改修(初期型・中期型・後期型)

ティーガーIには公式の「型」の区別はなく、生産中に細かな改修が月単位で続いています。「初期/中期/後期」は後世の研究者や模型界の呼び分けで、主にキューポラと転輪で区別します。モデル化では「何年何月のどの車台番号か」を決め、下の表でその時点の仕様を確定してください。

| 区分 | 時期 | 主な識別点 |
| --- | --- | --- |
| 初期型 | 1942年8月〜1943年6月 | ドラム型の高いキューポラ、ゴムタイヤ転輪24個/片側、砲塔側面の発煙弾発射器、ファイフェル・エアフィルター、HL210(1943年5月まで)、潜水装備 |
| 中期型 | 1943年7月〜1944年1月 | 新型砲塔と低い鋳造キューポラ、HL230、ツィメリット(1943年8〜9月〜)、発煙弾発射器廃止、潜水装備廃止 |
| 後期型 | 1944年2月〜8月 | 鋼製転輪16個/片側、砲塔天板40 mm、ティーガーII型装填手ハッチ、近接防御兵器、TZF 9c 単眼照準器(砲防盾の照準孔が1つ) |

### 月別の改修一覧

| 年月 | 主な改修 |
| --- | --- |
| 1942年5月 | 前部フェンダーを細い曲げ板に |
| 1942年8月 | 発煙弾発射器、エンジンハッチの通気スリット、蓋付き排気フラップ、III号戦車型の物入れ |
| 1942年10月 | 後部アンテナ基部廃止、ファイフェル・フィルター用ブラケット |
| 1942年11月 | ファイフェル・フィルター装着、側面フェンダー、砲防盾の補強 |
| 1942年12月 | 戦闘室暖房、砲塔の緊急脱出ハッチ、S マイン発射器の取付座 |
| 1943年1月 | S マイン発射器、マフラーガード、ティーガー専用の砲塔後部物入れ |
| 1943年2月 | 始動軸を車体後面下部へ、転輪リムのボルト18本 |
| 1943年3月 | 装填手用ペリスコープ、履帯ピンのリング止め |
| 1943年4月 | 転輪リムのボルト12本、起動輪ハブ変更 |
| 1943年5月 | **HL230 P45 エンジン**(車台番号 250251 〜) |
| 1943年6月 | 発煙弾発射器廃止、緩衝器取付変更 |
| 1943年7月 | **新型砲塔と鋳造キューポラ** |
| 1943年8月 | **ツィメリット**、前照炯を1個に、砲塔視察スリット拡幅 |
| 1943年9月 | 潜水渡渉装備の廃止 |
| 1943年10月 | 履帯に滑り止め(山形)、前照灯を中央へ、S マイン発射器廃止、ファイフェル・フィルター廃止 |
| 1943年11月 | 外部の砲身トラベリングロック、エンジン回転を 2,500 rpm に制限 |
| 1944年1月 | 近接防御兵器(供給不足で実際の装着は3月から) |
| 1944年2月 | **鋼製転輪**(車台番号 250822 〜)、主電源スイッチを戦闘室へ |
| 1944年3月 | **砲塔天板40 mm**、ティーガーII型装填手ハッチ |
| 1944年4月 | **TZF 9c 単眼照準器** |
| 1944年8月 | 生産終了(最終車台番号 251346) |

出典: 1943年11月までは Jentz「DW to Tiger I」の一覧([FineScale 掲示板への転載](https://forum.finescale.com/t/tiger-modifications/168562))、1944年は [Prado](https://id3486.securedata.net/fprado/armorsite/tiger1-05.htm)、[Tank Museum](https://tankmuseum.org/tiger-wheels/)、[tiger1.info](https://tiger1.info/EN/Engine-room-equipment.html)。後期型の小径誘導輪や砲塔天板のクレーン用ソケット(ピルツ)などは、本調査では一次資料を確認できていません **\[要確認\]**。各部隊での後付け改修や部品流用も多く、同じ月の車両でも外観が異なります。

## 12. 派生型と関連車両

ティーガーIの車体を使った派生型は、指揮戦車、シュトゥルムティーガー、現地改造車、教練車です。別設計のポルシェ案とその派生型も「ティーガー」の名で呼ばれるため、分けて示します。

### 12.1 ヘンシェル車体の派生型

| 名称 | 数 | 主な違い | 出典 |
| --- | --- | --- | --- |
| VK45.01(H) H2 | 試作のみ | 7.5 cm L/70 砲搭載案。不採用 | [Wikipedia](https://en.wikipedia.org/wiki/Tiger_I) |
| 指揮戦車 Sd.Kfz. 267 | 少数(各部隊に数両) | 同軸機銃を外して FuG 8(30 W、上級司令部との交信)を車体に追加。車体天板に磁器絶縁の星形アンテナ。砲塔の FuG 5 は2 m アンテナ | [historyofwar](https://www.historyofwar.org/articles/weapons_tiger_I.html)、[tiger1.info](https://tiger1.info/EN/Command-antennas.html) |
| 指揮戦車 Sd.Kfz. 268 | 少数 | FuG 7(20 W、空軍との交信)を追加。車体左側に1.4 m アンテナ | 同上 |
| シュトゥルムティーガー(38 cm RW 61 臼砲搭載突撃戦車) | 18両(1944年8月〜12月) | 砲塔を撤去し、前面150 mm(垂直から47°)の戦闘室に380 mm ロケット臼砲。弾重最大376 kg、射程6,000 m、搭載14発、後部に装填用クレーン。重量68 t、HL230 P45、鋼製転輪 | [Wikipedia](https://en.wikipedia.org/wiki/Sturmtiger)、[Tank Museum](https://tankmuseum.org/tiger-wheels/) |
| 「ベルゲティーガー」(s.Pz.Abt. 508 の現地改造) | 1両(3両説も) | 主砲を外し砲塔にジブ、後部にウインチ。英軍は回収車と報告したが、Jentz は地雷処理用の爆薬設置車とする。用途は未確定 | [Tank Museum](https://tankmuseum.org/tiger-recovery-vehicle-not/) \[差異\] |
| 教練用戦車(Fahrschulpanzer) | 不明 | 都市ガスや木炭ガスで走る操縦教育車 | [Wikipedia](https://en.wikipedia.org/wiki/Tiger_I) |
| 遠隔操縦指揮車(s.Pz.Abt. 301 FKL) | 不明 | B IV 爆薬運搬車を無線で操るための機材を追加 | [historyofwar](https://www.historyofwar.org/articles/weapons_tiger_I.html) |
| 「熱帯仕様」 | — | ファイフェル・エアフィルター装着車の通称。正式な別型ではない | 11章参照 |

指揮戦車の生産数と、無線機搭載で減らした主砲弾数は未確認です **\[要確認\]**。名称は1943年3月まで「Tiger Ausf. H1」、以後は「Tiger Ausf. E」です。

### 12.2 ポルシェ車体(VK45.01(P))とその派生型

| 名称 | 数 | 主な特徴 | 出典 |
| --- | --- | --- | --- |
| ティーガー(P) | 約100車体中、砲塔付きは少数 | 空冷 V10 ポルシェ Typ 101(各 15 L) × 2 → Siemens-Schuckert 発電機 → 履帯ごとの電動機(各 230 kW) → 15:1 最終減速 → 後部起動輪。縦置きトーションバーのボギー3組/片側、履帯幅640 mm、57〜59 t | [Wikipedia: Tiger (P)](<https://en.wikipedia.org/wiki/Tiger_(P)>) |
| フェルディナント / エレファント重駆逐戦車 | 91両(うち48両が1943年9月以降にエレファントへ改修) | 8.8 cm Pak 43/2 L/71 を固定戦闘室に搭載 | 同上 |
| 指揮戦車ティーガー(P) | 1両(車台番号 150013) | s.Pz.Jg.Abt. 653 に配備、1944年4月〜7月 | 同上、[tiger1.info](https://tiger1.info/EN/653-command-tank.html) |
| ベルゲパンツァー・ティーガー(P) | 3両 | 回収車 | 同上 |
| ラムティーガー | 3車体分の上部構造 | 市街戦用の体当たり車案。1943年中止 | 同上 |

ティーガーII(Pz.Kpfw. VI Ausf. B)は車体・砲塔とも別設計の後継車で、本書の対象外です。ただし HL230 と OLVAR 変速機を共有しているため、動力系の資料としては参考になります。

## 13. 現存車両・図面・技術資料の入手先

機械構造を正確にモデル化するには、「一次資料のマニュアルと図面」と「現存車両の実測」の両方が必要です。最優先は Tiger 131 と、tiger1.info が引用しているドイツ軍マニュアル群です。

### 13.1 主な現存車両

| 車両 | 所在 | 状態・特徴 | 出典 |
| --- | --- | --- | --- |
| Tiger 131(1943年2月完成、初期型、車台番号 250122) | 英国ボヴィントン戦車博物館(収蔵番号 E1951.23) | 唯一の走行可能車。s.Pz.Abt.504、1943年4月24日にチュニジアで鹵獲。エンジンは HL230 に換装 | [Wikipedia](https://en.wikipedia.org/wiki/Tiger_131)、[Tank Museum](https://www.tankmuseum.org/museum-online/vehicles/object-e1951-23)、[tiger1.info](https://tiger1.info/EN/Torsion-bars.html) |
| ソミュールのティーガー(後期型、車台番号 251114) | 仏ソミュール戦車博物館 | 展示。内部調査の記録がある | [Lone Sentry](https://lonesentry.com/panzer/tiger-tank-survivors.html)、[tiger1.info](https://tiger1.info/EN/Gunners-traverse.html) |
| ヴィモティエのティーガー | 仏ヴィモティエ町 | 屋外展示、状態不良 | [Lone Sentry](https://lonesentry.com/panzer/tiger-tank-survivors.html) |
| クビンカのティーガー | 露クビンカ(パトリオット・パーク) | ゴムタイヤ転輪の初期型、状態良好 | 同上 |
| レニノ・スネギリのティーガー | 露モスクワ近郊 | 試験射撃の標的で損傷大 | 同上 |
| アバディーンのティーガー(s.Pz.Abt.501) | 米国(長くアバディーン測試場、欧州で修復後にフォート・ベニングへ) | チュニジアで鹵獲。車台番号 250031 とされる **\[要確認\]** | [Lone Sentry](https://lonesentry.com/panzer/tiger-tank-survivors.html)、[Wikipedia](https://en.wikipedia.org/wiki/Tiger_I) |
| 部品からの復元車 | 豪オーストラリア戦車砲兵博物館、英 Wheatcroft Collection など | 部品を集めた復元。元部品の出自に注意 | [Wikipedia](https://en.wikipedia.org/wiki/Tiger_I) |
| シュトゥルムティーガー | 独ムンスター戦車博物館(車台番号 250174)、露クビンカ | 展示 | [Wikipedia](https://en.wikipedia.org/wiki/Sturmtiger) |

切断展示された Tiger 131 の原型 HL210 もボヴィントンにあり、エンジン内部のモデル化に役立ちます([Wikipedia](https://en.wikipedia.org/wiki/Tiger_131))。

### 13.2 一次資料(当時のマニュアル・図面)

| 資料 | 内容 | 入手先 |
| --- | --- | --- |
| D 656/21「Panzerkampfwagen Tiger Ausf. E」 | 車体の技術説明 | ボヴィントン戦車博物館アーカイブ(archive@tankmuseum.org)、独連邦公文書館軍事文書館(フライブルク)、古書市場 |
| D 656/23 操縦手ハンドブック | 操作・整備、潤滑表 | 同上 |
| D 656/27「Tigerfibel」(1943) | 乗員向け教範。回転数制限や運用の指示 | ボヴィントンが英独対訳版を2022年に刊行([Tank Museum](https://tankmuseum.org/article/tigerfibel-pre-order))。独語復刻版2014年([DDB](https://www.deutsche-digitale-bibliothek.de/item/DCFMTOXRU3THORC3TUSMW6FL65T7YNM5)) |
| Tiger Turret Manual | 砲塔・旋回装置・発射回路 | tiger1.info が引用 |
| Kraftfahrgerät Teil 3, Heft 60 | 部品カタログ(分解図) | tiger1.info が引用 |
| ヘンシェル・クルップ図面(例: J3154、3306、021 B 425 B1、2AKF31861U1B11、SK3426) | 寸法・形状 | tiger1.info の各記事、戦車博物館アーカイブ |
| 英米の鹵獲車両報告 | 実測・分解調査・冶金分析 | DTIC(ウォータータウン工廠報告群)、英国立公文書館、戦車博物館 |
| ドイツ軍の生産・部隊記録 | 生産数、改修指示 | 米国立公文書館 NARA のマイクロフィルム T78(例: T78 R621)([Panzerworld](https://panzerworld.com/pz-kpfw-tiger-ausf-e)) |

### 13.3 二次資料(書籍・ウェブ)

- **Jentz & Doyle「Germany's Tiger Tanks: D.W. to Tiger I」**(Schiffer、2000年)。改修履歴と設計の決定版です([Schiffer](https://schifferbooks.com/products/germ-tiger-tnk-dwtiger-1))。
- **Jentz & Doyle「Panzer Tracts No. 6」**(2001年)。
- **Spielberger「Der Panzerkampfwagen Tiger und seine Abarten」**(Motorbuch、図は Doyle)。動力系の記述が詳しいです([archive.org のテキスト](https://archive.org/stream/TIGERI/TIGER%20I_djvu.txt))。
- **Lloyd, Balkwill, Johnson「A Modern Study of Fgst. Nr. 250031」**。現存車の詳細調査です(tiger1.info が引用)。
- **[tiger1.info](https://tiger1.info/vehicle.html)**(David Byrden)。Tiger 131 など現存車の実測とドイツ図面を照合した部品単位の記事が最も充実しています。本書でも多く引用しました。
- **[Tiger I Information Center](https://www.alanhamby.com/technical.shtml)**(Alan Hamby)、**[Panzerworld](https://panzerworld.com/pz-kpfw-tiger-ausf-e)**。
- **Tiger 131 の修復記録**: 戦車博物館の連載記事(例: [Part IX](https://tankmuseum.org/?p=12888)、[Tiger Engine Removal](https://tankmuseum.org/article/tiger-engine))。

### 13.4 実測の進め方(提案)

博物館アーカイブへの問い合わせで、図面の写しと実測・録音の可否を確認するのが最短です。録音はエンジン始動、アイドル、各回転数、変速、旋回、走行を、車内と車外の複数距離・方向で取ると、物理モデルの校正に使えます **\[提案\]**。

## 14. 未解決の点と次の調査

機械モデルと音響モデルを作る前に、次の数値を一次資料か実測で確定させる必要があります。上から優先度が高い順です。

- [ ] エンジンのトルク曲線、点火順序、アイドル回転数、圧縮比(6.8 か 7.5 か)、HL210 の詳細諸元。マイバッハの整備書と切断展示の HL210 で確認
- [ ] 排気管の長さ・曲り、マフラーの内部構造。音響に最も効くため Tiger 131 で実測
- [ ] 冷却ファンの直径・羽根枚数・2段変速の比、ラジエーター寸法。Kraftfahrgerät Teil 3, Heft 60 と D 656/21
- [ ] OLVAR の各段の実ギア比と歯数、L600C の内部比、起動輪歯数とピッチ円径。これで変速段ごとの総減速比が確定する
- [ ] トーションバーの材質とアーム長、転輪ストローク、誘導輪の位置と張力調整機構
- [ ] 砲塔リング径、手動旋回のギア比、駐退長、平衡機、砲口制退器の寸法
- [ ] 装甲鋼の成分分析(DTIC のウォータータウン工廠報告でティーガーのものを探す)
- [ ] 指揮戦車の生産数と弾薬搭載数、後期型の小径誘導輪とピルツの導入時期
- [ ] アバディーンのティーガーの車台番号と現在の所在

資料間で食い違う主な値は、生産数(1,347 / 1,349 / 1,355)、全幅、燃料搭載量(534〜569 L)、転輪タイヤ幅(75 / 95 mm)、俯仰角、HL230 の圧縮比とブロック材質、全周旋回時間です。本文ではいずれも \[差異\] として両方を併記しています。

## 15. 出典

本書の作成で実際に開いたページです(2026年12月13日参照)。

**総合・諸元**

- [Wikipedia: Tiger I](https://en.wikipedia.org/wiki/Tiger_I)
- [Wikipedia: Tiger 131](https://en.wikipedia.org/wiki/Tiger_131)
- [Panzerworld: Panzerkampfwagen Tiger Ausf. E](https://panzerworld.com/pz-kpfw-tiger-ausf-e)、[German Armor Engines](https://panzerworld.com/german-armor-engines)
- [Tiger I Information Center: Technical Specifications](https://www.alanhamby.com/technical.shtml)
- [Prado Armor Site: Tiger I](https://id3486.securedata.net/fprado/armorsite/tiger1.htm)、[同 1943〜44年](https://id3486.securedata.net/fprado/armorsite/tiger1-05.htm)
- [Spielberger「Der Panzerkampfwagen Tiger und seine Abarten」(archive.org)](https://archive.org/stream/TIGERI/TIGER%20I_djvu.txt)
- [historyofwar.org: Tiger I](https://www.historyofwar.org/articles/weapons_tiger_I.html)

**tiger1.info(David Byrden)**

- [Hull dimensions](https://tiger1.info/EN/Hull-dimensions.html)、[Welded hull plates](https://tiger1.info/EN/Welded-hull-plates.html)、[Suspension main axes](https://tiger1.info/EN/Suspension-main-axes.html)
- [Radiators](https://tiger1.info/EN/Radiators.html)、[Engine cooling system](https://tiger1.info/EN/Exhaust-cooling-system.html)、[HL230 fan drive](https://tiger1.info/EN/HL230-fan-drive.html)、[HL210 fan drive](https://tiger1.info/EN/HL210-fan-drive.html)、[Fan clutches for HL210](https://tiger1.info/EN/Fan-clutches-for-HL210.html)、[Main fans](https://tiger1.info/EN/AH-main-fans.html)、[Engine room equipment](https://tiger1.info/EN/Engine-room-equipment.html)、[Starter clutch](https://tiger1.info/EN/Starter-clutch.html)
- [Final reduction gearbox](https://tiger1.info/EN/Final-reduction-gearbox.html)、[Torsion bars](https://tiger1.info/EN/Torsion-bars.html)、[Shock absorbers](https://tiger1.info/EN/Shock-absorbers.html)、[Tracks](https://tiger1.info/EN/Tracks.html)
- [Turret hydraulic gearbox](https://tiger1.info/EN/Turret-hydraulic-gearbox.html)、[Gunner's traverse](https://tiger1.info/EN/Gunners-traverse.html)、[Gunner's pedals](https://tiger1.info/EN/Gunners-pedals.html)、[Traverse gears](https://tiger1.info/EN/Traverse-gears.html)、[Firing circuit](https://tiger1.info/EN/Firing%20circuit%20in%20old%20turrets.html)、[Command antennas](https://tiger1.info/EN/Command-antennas.html)

**エンジン・動力系**

- [Wikipedia: Maybach HL230](https://wikiwand.com/en/Maybach_HL230)、[NamuWiki: マイバッハ HL230](https://en.namu.wiki/w/%EB%A7%88%EC%9D%B4%EB%B0%94%ED%9D%90%20HL230)
- [kedoki: OLVAR 変速機の原理(露語)](https://kedoki.livejournal.com/127763.html)
- [Hitech Creations 掲示板: 二重差動操向の解説](https://bbs.hitechcreations.com/smf/index.php/topic,301210.120.html)

**装甲・武装**

- [Wikipedia: 8.8 cm KwK 36](https://en.wikipedia.org/wiki/8.8_cm_KwK_36)
- [Lone Sentry: German tank and armored car sights(TM-E 30-451)](https://lonesentry.com/blog/german-tank-and-armored-car-sights.html)
- [War Thunder 旧wiki: Tiger H1](https://old-wiki.warthunder.com/Tiger_H1)
- [DTIC ADA954197(III号戦車装甲の冶金調査)](https://apps.dtic.mil/sti/pdfs/ADA954197.pdf)

**走行装置・改修・派生型・現存車**

- [Tank Museum: Tiger Wheels](https://tankmuseum.org/tiger-wheels/)、[Two Widths of Track](https://tankmuseum.org/two-widths-track/)、[Mystery of the Tiger Recovery Vehicle](https://tankmuseum.org/tiger-recovery-vehicle-not/)、[Tigers United](https://tankmuseum.org/article/tigers_united)、[Tigerfibel 英訳版](https://tankmuseum.org/article/tigerfibel-pre-order)
- [FineScale 掲示板: Jentz の改修一覧](https://forum.finescale.com/t/tiger-modifications/168562)
- [Wikipedia: Tiger (P)](<https://en.wikipedia.org/wiki/Tiger_(P)>)、[Wikipedia: Sturmtiger](https://en.wikipedia.org/wiki/Sturmtiger)
- [Lone Sentry: Surviving Tiger I](https://lonesentry.com/panzer/tiger-tank-survivors.html)
- [Deutsche Digitale Bibliothek: D 656/27](https://www.deutsche-digitale-bibliothek.de/item/DCFMTOXRU3THORC3TUSMW6FL65T7YNM5)

**音響**

- [DTIC ADA458620: TARDEC 音響アレイによる履帯音の測定(1999)](https://apps.dtic.mil/sti/pdfs/ADA458620.pdf)
- [SAE 870998: Analytical Method of Tracked Vehicles Hull Interior Noise Evaluation](https://saemobilus.sae.org/papers/analytical-method-tracked-vehicles-hull-interior-noise-evaluation-870998)
