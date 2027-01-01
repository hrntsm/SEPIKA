# 対称H形鋼梁・柱の引張力と強軸曲げ

[鋼梁・柱の組合せ応力検定の項目一覧](../03_04_鋼梁_柱の組合せ応力検定.md)

## 規準の式

『鋼構造許容応力度設計規準』2019年版6.2（p.15、解説 p.61）では、式(6.3)で引張側、式(6.4)で曲げ圧縮側を照査します。

無欠損の上下対称H形断面について、両縁の曲げ応力度の絶対値を \\(\sigma_{by}\\) とすると、各比は次の形になります。

\\[
R_t=\frac{\sigma_t+\sigma_{by}}{f_t},\qquad
R_c=\frac{\sigma_{by}-\sigma_t}{f_b}
\\]

## SEPIKAの判定条件

断面形状が確定した無欠損の対称H形鋼梁・柱で、引張軸力 \\(N>0\\)、弱軸曲げ \\(M_y=0\\)、材軸ねじり \\(M_x=0\\) が条件です。

- 梁の \\(f_b\\) には[梁の横座屈条件](../steel-beam-bending/allowable-stress.md)を適用します。
- 曲げ圧縮側に圧縮が残るときは、\\(R_t\\) と \\(R_c\\) の大きい方を採用します。
- 柱で \\(\sigma_t\ge\sigma_{by}\\) の場合は全断面が引張です。横座屈を考慮せず引張側だけを照査します。

柱の二軸曲げでは、全断面が引張の場合に限り、式(6.3)を準用します。規準6.2で示される一軸の式と、[SEPIKAが二軸のときに使う式](../steel-column-brace/tension.md)の違いを確認できます。

<div class="impl-ref">

**実装参照**　`crates/sepika-design-jp/src/steel/mod.rs`、`crates/sepika-design-jp/src/steel/beam.rs`、`crates/sepika-design-jp/src/steel/column.rs`。

</div>
