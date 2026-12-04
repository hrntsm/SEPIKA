# 溝形断面

断面せいを H、フランジ幅を B、ウェブ厚を tw、フランジ厚を tf とします。寸法の単位は mm です。
矩形の上下フランジと、高さ \\(h_w=H-2t_f\\) の矩形ウェブで表します。

\\[
A=2Bt_f+h_wt_w,\qquad
I_y=\frac{BH^3-(B-t_w)h_w^3}{12}
\\]

面積 A は mm²、断面二次モーメント Iy・Iz は mm⁴ です。Iz は幅方向の図心を求め、上下フランジとウェブの各二次モーメントに平行軸の項を加えます。塑性断面係数 Zp は断面をせい方向の矩形帯に分けて、[等面積軸まわり](plastic-modulus.md)で算定します。

ねじり定数 J [mm⁴] は薄肉開断面式で求めます。用途と注意事項は[ねじり定数と適用条件](torsion.md)を参照してください。

\\[ J=\frac{2Bt_f^3+h_wt_w^3}{3} \\]

<div class="impl-ref">

**実装参照**：`SectionShape::SteelChannel` の断面諸量（`crates/sepika-core/src/section_shape/properties.rs`）。

</div>
