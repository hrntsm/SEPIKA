# 山形断面

せい方向の脚長を a、幅方向の脚長を b、両脚に共通の板厚を t とします。寸法は mm です。脚の重なりを一度だけ数えるよう、寸法 a×t と t×(b−t) の二つの矩形に分けます。

\\[ A=t(a+b-t) \\]

面積 A は mm² です。断面二次モーメント Iy・Iz は、二つの矩形の[面積図心と平行軸の定理](area-composition.md)で合成します。算定軸は図心を通り脚と平行な幾何軸です。Iy に対応する塑性断面係数 Zp は、同方向の[等面積軸まわり](plastic-modulus.md)で求めます。

ねじり定数 J [mm⁴] は薄肉開断面として扱います。

\\[ J=\frac{(a+b-t)t^3}{3} \\]

<div class="impl-ref">

**実装参照**：`SectionShape::SteelAngle` の断面諸量（`crates/sepika-core/src/section_shape/properties.rs`）と `angle_centroid`（`crates/sepika-core/src/section_shape/geometry.rs`）。

</div>
