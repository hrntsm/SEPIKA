# 算定式（梁）

[鋼梁・柱の組合せ応力検定の項目一覧](../03_04_鋼梁_柱の組合せ応力検定.md)

## 規準の照査とSEPIKAの適用範囲

『鋼構造許容応力度設計規準』2019年版の6.1は圧縮力と曲げ、6.2は引張力と曲げの照査を扱います。以下はSEPIKAが断面形状と荷重状態に応じて用いる検定式です。

- [対称H形鋼の引張と強軸曲げ](tension.md)には、規準の式(6.3)・(6.4)を使います。
- [幅厚比の限度を超えるH形鋼](../03_鋼構造_断面検定.md#幅厚比の限度を超えるh形鋼の照査)では、有効断面で照査できる場合に圧縮縁・引張縁の応力度を用います。
- 二軸曲げの各項の合成と、円形鋼管で合成モーメントを用いる扱いはSEPIKAの計算方法です。

## SEPIKAが使う応力度

[局所軸と強軸・弱軸の対応](../03_01_鋼部材の方向_記号_単位.md)により、強軸側に \\(M_z\\)、弱軸側に \\(M_y\\) を使います。応力度は N/mm² です。

\\[
\sigma_{ax}=\frac{|N|}{A},\qquad
\sigma_{by}=\frac{|M_z|}{Z_{\mathrm{strong}}},\qquad
\sigma_{bz}=\frac{|M_y|}{Z_{\mathrm{weak}}}
\\]

円形鋼管では両軸の曲げを次の値で代表させます。

\\[
\sigma_b=\frac{\sqrt{M_z^2+M_y^2}}{Z}
\\]

## 全断面を用いる場合の組合せ比

\\(\sigma_{ax}\\) を圧縮時は \\(\sigma_c\\)、引張時は \\(\sigma_t\\) と表します。対称H形鋼の引張と強軸曲げには上記の専用式を適用します。

| 軸力 | 円形鋼管以外 | 円形鋼管 |
|---|---|---|
| 圧縮 | \\(\dfrac{\sigma_c}{f_c}+\dfrac{\sigma_{by}}{f_b}+\dfrac{\sigma_{bz}}{f_t}\\) | \\(\dfrac{\sigma_c}{f_c}+\dfrac{\sigma_b}{f_b}\\) |
| 引張または0 | \\(\dfrac{\sigma_t+\sigma_{by}+\sigma_{bz}}{f_t}\\) | \\(\dfrac{\sigma_t+\sigma_b}{f_t}\\) |

表の組合せ比と単独曲げの各比のうち、最大値を用います。判定の上限は1です。

- 円形鋼管以外の単独曲げは \\(\sigma_{by}/f_b\\) と \\(\sigma_{bz}/f_t\\) です。
- 円形鋼管の単独曲げは \\(\sigma_b/f_b\\) です。
- 対称H形鋼の引張と強軸曲げでは、式(6.3)・(6.4)で得た比に対して単独曲げの比を重ねて比較しません。

## 圧縮時の細長比

許容圧縮応力度 \\(f_c\\) には、強軸側・弱軸側の細長比の大きい方を使います。

\\[
i_y=\sqrt{I_y/A},\qquad i_z=\sqrt{I_z/A}
\\]
\\[
\lambda=\max\left(\frac{l_{ky}}{i_y},\frac{l_{kz}}{i_z}\right)
\\]

両軸の座屈長さが同じ \\(l_k\\) の場合は、\\(\lambda=l_k/\min(i_y,i_z)\\) です。[座屈長さの直接指定と既定値](../03_06_鋼部材の座屈長さ_有効細長比.md)も参照してください。

<div class="impl-ref">

**実装参照**　`crates/sepika-design-jp/src/steel/beam.rs`、`crates/sepika-design-jp/src/steel/mod.rs`、`crates/sepika-design-jp/src/member_design_check.rs`。

</div>
