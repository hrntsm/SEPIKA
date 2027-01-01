# 採用式と出典の対応

[一軸材料構成則（ファイバー断面用）](../01_一軸材料構成則.md)の項目一覧

## 鋼材・鉄筋の遷移曲線

### 文献に示された式

- **Menegotto & Pinto（1973）**　IABSE vol.13、p.16 Fig.2には、二つの漸近線を結ぶ曲線と \\( R \\) による曲率変化が示されています。
- **Filippou, Popov & Bertero（1983）**　UCB/EERC-83/19、§3.1、pp.31–33、式(3.4)～(3.7)、Figs.3.1～3.3には、正規化、反転時の更新、\\( R \\) の劣化則が示されています。
- 同報告の [pp.34–35、式(3.8)](https://nehrpsearch.nist.gov/static/files/NSF/PB84192020.pdf#page=60) は、等方硬化に対応して降伏漸近線を移動させる方法を示します。

### SEPIKAの採用値

[Menegotto–Pintoモデル](menegotto-pinto.md)では、正負両分枝を同じ式で表すために絶対値を使い、漸近線の交点は2直線の式を連立して求めます。

| 項目 | Filippou ほか（1983）の使用値 | SEPIKAの既定 |
|---|---|---|
| \\( R_0,a_1,a_2 \\) | 20、18.5、0.15 | 同じ値 |
| \\( a_3,a_4 \\) | 0.01、7 | 0、1。等方硬化を無効とする |

- **曲率**　[劣化後の曲率パラメータ](menegotto-pinto.md#曲率パラメータ-r-の劣化則)には、SEPIKAで下限 \\( R=1 \\) を設けています。
- **降伏後の勾配**　漸近勾配比の既定は \\( b=0 \\) です。
- **等方硬化**　[ひずみ範囲に基づく式](menegotto-pinto.md#等方硬化則)と、同報告の式(3.8)の一致は未確認です。
- **数値処理**　[ゼロ応力近傍と大ひずみでの式変形](menegotto-pinto.md#ゼロ応力近傍と大ひずみでの数値評価)には同じ構成式を使います。

### 参照文献

1. Menegotto & Pinto（1973）[*Method of Analysis for Cyclically Loaded R.C. Plane Frames Including Changes in Geometry and Non-Elastic Behavior of Elements under Combined Normal Force and Bending*](https://doi.org/10.5169/seals-13741)
2. Filippou, Popov & Bertero（1983）[*Effects of Bond Deterioration on Hysteretic Behavior of Reinforced Concrete Joints*](https://nehrpsearch.nist.gov/static/files/NSF/PB84192020.pdf#page=57)

## コンクリートの圧縮包絡線

### 建築研究報告とRC規準の参照箇所

- 青山博之ほか『鉄筋コンクリート造建築物の超軽量・超高層化技術の開発』建築研究報告 No.139（2001）、[§3.3.4 pp.57–58、式(5)、(8)、(9)、(14)](https://www.kenken.go.jp/japanese/contents/publications/report/139/4.pdf#page=33) に、横拘束を受けるコンクリートの圧縮応力とひずみの関係があります。
- 日本建築学会『鉄筋コンクリート構造計算規準・同解説』第10版（2024年）3条解説(4)、p.53では、普通コンクリートの設計式を検討した強度範囲が18～60 N/mm²です。

### SEPIKAのコンクリートファイバー

[NewRCの圧縮包絡線](newrc.md)では、次の条件を使います。

- 式(9)の横拘束の寄与を0とし、強度項にはMPa単位の値を入れます。
- 初期接線には材料のヤング係数を使います。
- RC規準の設計式の検討範囲を、普通コンクリートの入力条件 \\( 18\le F_c\le60 \\) N/mm² として採用します。

<div class="impl-ref">

**実装参照**　`crates/sepika-material/src/uniaxial/menegotto_pinto.rs`、`crates/sepika-material/src/newrc.rs`、`crates/sepika-element/src/frame/fiber/mod.rs`。

</div>
