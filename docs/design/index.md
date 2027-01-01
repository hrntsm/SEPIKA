# 設計

検定比や耐力を読むときは、**対象部材・荷重の組合せ・評価位置**を先に確認してください。
原典の要求と SEPIKA の算定条件の見分け方は、[法令・規準との関係](../theory/fundamentals/reference/sources.md)で説明します。

| 確認したいこと | 参照先 |
| --- | --- |
| 長期・短期に、どの断面で何を検定したか | [許容応力度・部材検定](allowable/index.md)、[荷重継続時間と検定範囲](allowable/basis/duration.md)、[危険断面と長さの意味](allowable/basis/locations.md) |
| 部材・接合部の終局耐力をどう求めたか | [部材終局耐力](ultimate/index.md) |
| 層間変形角、剛性率・偏心率、保有水平耐力をどう評価したか | [建物全体の耐震評価](seismic/index.md) |

入力からの実行手順は[解析の実行手順](../guide/analysis/index.md)、画面で確認できる範囲は[解析結果の切り替え](../guide/results/14_ナビゲータの解析結果ツリー.md)を参照してください。

## 部材から探す

| 部材 | 許容応力度・部材検定 | 終局耐力・増分解析・部材種別 |
| --- | --- | --- |
| RC梁 | [許容曲げ](allowable/02_01_RC梁の許容曲げ.md)、[せん断](allowable/02_02_RC梁のせん断検定.md)、[付着・定着](allowable/02_07_RC梁の付着_定着検定.md) | [曲げ終局耐力](ultimate/01_01_RC梁の曲げ終局耐力と曲げ終局時せん断力.md)、[終局せん断耐力](ultimate/02_01_RC梁_柱の終局せん断耐力_荒川mean式.md) |
| RC柱 | [軸力・二軸曲げ](allowable/02_03_RC柱の軸力_二軸曲げ検定.md)、[せん断](allowable/02_04_RC柱のせん断検定.md) | [終局曲げ耐力](ultimate/01_02_RC柱の軸力を考慮した終局曲げ耐力.md)、[軸終局耐力](ultimate/02_04_RC柱の軸終局耐力.md) |
| RC耐震壁 | [許容せん断](allowable/02_11_RC耐震壁の許容せん断検定.md) | [終局せん断耐力](ultimate/08_03_RC壁の終局せん断耐力_荒川min_mean.md) |
| RC柱梁接合部 | [接合部のせん断](allowable/02_06_RC柱梁接合部のせん断検定.md) | [接合部の終局耐力](ultimate/03_RC_柱梁接合部_終局耐力.md) |
| 鋼梁 | [曲げ・横座屈](allowable/03_02_鋼梁の曲げ_横座屈検定.md)、[せん断](allowable/03_03_鋼梁_柱のせん断検定.md) | [曲げヒンジ](ultimate/10_01_線材の曲げヒンジ判定用耐力.md)、[せん断降伏](ultimate/10_02_線材のせん断降伏判定用耐力.md)、[幅厚比種別](seismic/member-rank/steel.md) |
| 鋼柱 | [軸力・曲げ](allowable/03_05_鋼柱_ブレースの軸力_曲げ検定.md)、[せん断](allowable/03_03_鋼梁_柱のせん断検定.md) | [材端集中ばね](../theory/nonlinear/nonlinear-beam/end-spring.md)、[幅厚比種別](seismic/member-rank/steel.md) |
| ブレース | [設計用軸力](allowable/steel-column-brace/brace.md)、[部材検定](allowable/03_05_鋼柱_ブレースの軸力_曲げ検定.md) | [筋かいの種別](seismic/member-rank/steel-brace.md) |
| S柱梁接合部 | [仕口パネルの検定](allowable/07_01_S柱梁接合部の仕口パネル検定.md) | [仕口パネルの降伏耐力](allowable/steel-joint/strength.md) |

小梁・床板・独立鋼間柱は [小梁・床板・間柱の検定](allowable/05_小梁・床の断面検定.md) で、対象とする荷重と支持条件を確認できます。
