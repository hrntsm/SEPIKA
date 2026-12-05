# 中実円形断面

中実丸鋼とRC円形柱の幾何性能です。直径 D は mm、面積 A は mm²、断面二次モーメント I とねじり定数 J は mm⁴ です。図心を通るどの軸でも I は同じです。

\\[
A=\frac{\pi D^2}{4},\qquad I=\frac{\pi D^4}{64},\qquad J=\frac{\pi D^4}{32}
\\]

中実丸鋼の塑性断面係数 Zp [mm³] は \\(D^3/6\\) です。RCの耐力算定は[設計の検定ページ](../../design/index.md)を参照してください。

<div class="impl-ref">

**実装参照**：`SectionShape::SteelRoundBar` と `SectionShape::RcColumnCircle` の断面諸量（`crates/sepika-core/src/section_shape/properties.rs`）。

</div>
