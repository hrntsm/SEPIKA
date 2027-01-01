# ねじり定数と適用条件

## 自由ねじり

J は Saint-Venant のねじり定数 [mm⁴] です。一般に極断面二次モーメント Iy+Iz とは異なり、
そり定数 Iw [mm⁶] や耐力用のねじり断面係数 C [mm³] とも区別します。

材軸を x、断面内を y・z とし、一様自由ねじりでは次の関係を用います。

\\[ T=GJ\\theta^{\\prime},\qquad \theta=\frac{TL}{GJ} \\]

T は Nmm、G は N/mm²、材長 L は mm、ねじり率 θ′ は 1/mm、ねじれ角 θ は rad です。

同じ G・T・L では、ねじれ角は J に反比例します。
横座屈でも GJ がねじり抵抗に寄与するため、J のモデル差を断面公式の丸め誤差だけで評価しないでください。

断面形状ごとの式と適用範囲は [H形断面](h-section.md#ねじり定数)、[角形鋼管](box-section.md#ねじり定数)、[中実矩形](rectangle.md#矩形ねじり定数)を参照してください。

<div class="impl-ref">

**実装参照**　`crates/sepika-core/src/section_shape/properties.rs`、`crates/sepika-element/src/frame/beam/stiffness.rs`。

</div>
