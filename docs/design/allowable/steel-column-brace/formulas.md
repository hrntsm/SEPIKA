# 算定式（柱・ブレース）

[鋼柱・ブレースの軸力・曲げ検定の項目一覧](../03_05_鋼柱_ブレースの軸力_曲げ検定.md)

## 規準が扱う組合せ

『鋼構造許容応力度設計規準』2019年版の6.1は軸圧縮と曲げ、6.2は軸引張と曲げの照査を扱います。11.9(4)は充腹柱の軸力と曲げの検定にこれらの式を参照しています。

## SEPIKAの柱の検定

応力度は N/mm² です。[断面性能と曲げ方向の対応](../03_01_鋼部材の方向_記号_単位.md)に従い、曲げ応力度の絶対値を次のように表します。

\\[
\sigma_{by}=\frac{|M_z|}{Z_{\mathrm{strong}}},\qquad
\sigma_{bz}=\frac{|M_y|}{Z_{\mathrm{weak}}}
\\]

### 圧縮と曲げ

全断面での一般式は次のとおりです。\\(f_c\\) には座屈を考慮した許容圧縮応力度を使います。

\\[
R=\frac{\sigma_c}{f_c}+\frac{\sigma_{by}}{f_b}
  +\frac{\sigma_{bz}}{f_t}
\\]

[幅厚比の限度を超えた対称H形鋼柱](compression.md)で有効断面を使う場合は、圧縮側と引張側の比を別々に求めます。

### 引張と曲げ

[対称H形鋼柱の引張と曲げ](tension.md)は、断面内に圧縮が残るかどうかで分けます。

| 条件 | 検定比の扱い |
|---|---|
| 全断面引張。\\(\sigma_t\ge\sigma_{by}+\sigma_{bz}\\) | 横座屈を考慮せず、引張側の比を用いる。二軸曲げは規準の式(6.3)を準用 |
| 強軸曲げのみで圧縮が残る | [式(6.3)と式(6.4)](../combined-stress/tension.md)の大きい比 |
| 二軸曲げで圧縮が残る | [算定できる項と圧縮側の扱い](tension.md#二軸曲げで圧縮が残る場合)を参照 |

上記の専用式を適用しない位置で各項を算定できるとき、引張の一般式は次のとおりです。

\\[
R=\frac{\sigma_t}{f_t}+\frac{\sigma_{by}}{f_b}
  +\frac{\sigma_{bz}}{f_t}
\\]

### 円形鋼管柱

圧縮・引張とも、二つの曲げ項を次の合成曲げによる \\(\sigma_b/f_b\\) に置き換えます。

\\[
\sigma_b=\frac{\sqrt{M_z^2+M_y^2}}{Z_{\mathrm{strong}}}
\\]

## SEPIKAのブレースの検定

[設計用軸力](brace.md)から、圧縮は \\(\sigma_c/f_c\\)、引張は \\(\sigma_t/f_t\\) で照査します。

<div class="impl-ref">

**実装参照**　`crates/sepika-design-jp/src/steel/column.rs`、`crates/sepika-design-jp/src/steel/brace.rs`、`crates/sepika-design-jp/src/steel/mod.rs`。

</div>
