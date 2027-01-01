# 平鋼

幅を B、板厚を t とします。寸法は mm、面積 A は mm²、断面二次モーメント Iy・Iz は mm⁴、塑性断面係数 Zp は mm³ です。断面表の Iy は板厚方向の寸法を、Iz は幅方向の寸法を三乗する側の値です。

\\[
A=Bt,\qquad I_y=\frac{Bt^3}{12},\qquad I_z=\frac{tB^3}{12},\qquad Z_p=\frac{Bt^2}{4}
\\]

ねじり定数は[中実矩形の式](rectangle.md#矩形ねじり定数)を使います。剛性に用いるせん断有効断面積と部材検定での扱いは[せん断有効断面積](03_せん断有効断面積_As.md#平鋼中実丸鋼の検定範囲)を参照してください。

<div class="impl-ref">

**実装参照**　`SectionShape::SteelFlatBar` の断面諸量（`crates/sepika-core/src/section_shape/properties.rs`）。

</div>
