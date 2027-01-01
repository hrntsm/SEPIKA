# 塑性断面係数の算定範囲

## 塑性断面係数 Zp の算定範囲

\\( Z\_p \\) はすべての鋼断面形状について算定します。
対象は H 形・箱形・円形鋼管・T 形・溝形・平鋼・中実丸鋼で、RC は対象外です。

H形と箱形は、フィレット・角Rを含む閉形式で求めます。[H形断面](h-section.md)・[角形鋼管](box-section.md)
円形鋼管と中実丸鋼も閉形式で求めます。

それ以外は断面を水平な矩形帯へ分解し、**等面積軸**（断面積を上下 2 等分する水平軸）まわりに \\( Z\_p = \int |y - y\_p| \\, dA \\) を積分します。
等面積軸は弾性図心とは一般に一致しません。
とくに T 形のような非対称断面では、両者の差が大きくなります。

\\( Z\_p \\) を求める軸の方向は \\( I\_y \\) と同じで、位置は等面積軸です。
\\( Z\_p \\) もその方向の等面積軸まわりで定義するため、形状係数 \\( Z\_p/Z\_e \\) が意味を持ちます。

<div class="impl-ref">

**実装参照**　`sepika_core::section_shape::SectionShape::{calc_area, calc_iy, calc_iz, calc_j, plastic_modulus_strong}`（`crates/sepika-core/src/section_shape/properties.rs`）が算定します。
非対称断面（溝形、T 形）は図心を求めて平行軸定理で合成します。

</div>
