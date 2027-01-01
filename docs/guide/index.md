# 使い方

初めて使う場合は、[例題で断面を変更する](model/workspace/index.md#例題で断面を変更する)と、変更前後の検定比を比較できます。Windows 版・Web 版で自分の物件を計算する手順は次のとおりです。

1. [架構を作り](model/03_架構作成ウィザード.md)、断面・床板・壁版と[荷重](model/loads/index.md)を入力します。
2. [準備計算](preparation/index.md)で部材の接続、階重量、地震力と診断を確認します。
3. [応力解析](analysis/static.md)で荷重ごとの応答を確認し、[検定比図](results/06_検定比の表示.md)で支配する組合せと未検定の項目を調べます。
4. 計算書に使うときは、[計算実行](files/index.md#計算を実行して記録を保存する)で「断面算定まで」を実行して物件を保存し、[出力](files/index.md#計算書と図面を保存する)で記録を照合します。

**「応力解析」「一括検定」で図を更新しても、計算書用の記録は更新されません。** [解析の実行手順](analysis/index.md)で画面から実行できる範囲を確認してください。

式や判定の根拠を調べるときは、[法令・規準とSEPIKAの算定条件](../theory/fundamentals/reference/sources.md)から、原典の箇所とプログラムで使う既定値・適用範囲を確認できます。

## 画面と基本操作

- [Windows 版とWeb 版の画面と基本操作](model/workspace/index.md)
- [テーブル編集とグリッド操作](model/07_テーブル編集とグリッド操作.md)
- [文字と状態表示](model/15_文字と状態表示.md)

## モデル入力

- [基本操作・モデル入力](model/index.md)
- [通り芯](model/01_通り芯.md)
- [断面の符号と階](model/02_断面の符号と階.md)
- [架構作成](model/03_架構作成ウィザード.md)
- [立体グリッドとスナップ](model/04_立体グリッドとスナップ.md)
- [階への複製](model/05_階への複製.md)
- [断面用途](model/08_断面用途.md)
- [梁・柱・ブレースの端別XYZ偏心](model/09_梁の鉛直偏心.md)
- [床板の入力](model/12_床板の入力.md)
- [壁版の入力](model/13_壁版の入力.md)

## 荷重の入力

- [荷重の入力](model/loads/index.md)

## 準備計算

- [準備計算](preparation/index.md)
- [階の分布](preparation/01_階の分布.md)
- [地震力（Ai 分布）](preparation/02_地震力_Ai分布.md)
- [剛域](preparation/04_剛域.md)
- [ねじり解放](preparation/05_ねじり解放.md)
- [仕口パネル](preparation/06_仕口パネル.md)
- [断面性能](preparation/07_断面性能.md)
- [幅厚比](preparation/08_幅厚比.md)
- [RC柱の形状条件](preparation/08_02_RC柱の形状条件.md)
- [部材剛性](preparation/09_部材剛性.md)
- [荷重集計](preparation/10_荷重集計.md)
- [計算書の保存と記載事項の確認](preparation/11_出力と保存.md)
  - [混構造の青葉事務所の計算例](preparation/report-office.md)、[章別の確認事項](preparation/report-chapters.md)、[図と計算根拠](preparation/report-figures.md)、[CSV](preparation/report-csv.md)

## 解析の実行

- [解析の実行手順](analysis/index.md)
- [波形ライブラリ](files/formats/04_波形ライブラリ.md)

## 結果の確認

- [結果の表示](results/index.md)
- [変形図の表示倍率](results/01_変形図の表示倍率.md)
- [柱・梁の変形曲線とたわみ](results/02_梁の内部たわみ表示.md)
- [応力図・変形図・反力図の切り替え](results/03_応力図への変形の重ね表示.md)
- [床・二次部材の節点変位と表示用の補間](results/04_床・二次部材の変形追従.md)
- [支点と剛床の表示](results/05_支持条件・剛床マークの表示.md)
- [検定比の表示](results/06_検定比の表示.md)
- [準備後のモデルの読み方](results/07_モデル化の表示.md)
- [応力図の描画点と断面力の読取り](results/08_応力図の曲線補間.md)
- [増分解析のヒンジ記録](results/09_ヒンジ図の表示.md)
- [時刻歴の詳細記録と部材応答](results/10_時刻歴アニメーションの表示.md)
- [時刻歴の階・層の最大応答](results/11_層応答分布グラフの表示.md)
- [構面の表示（軸組図・伏図）](results/12_構面の表示.md)
- [質点系の固有モードと時刻歴応答](results/13_質点系の3D表示.md)
- [解析結果の切り替え](results/14_ナビゲータの解析結果ツリー.md)
- [床板・壁版の表示](results/15_床板・壁版の表示.md)
- [壁の確定ステップ応答](results/16_壁の確定ステップ応答.md)

## 保存・入出力

- [保存・入出力](files/index.md)
- [モデル入出力](files/formats/index.md)
- [OVIKA プロジェクト形式（.ovika）](files/formats/01_プロジェクト形式_ovika.md)
