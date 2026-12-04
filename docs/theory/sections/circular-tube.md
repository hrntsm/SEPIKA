# 円形鋼管の断面性能

外半径を r、内半径を ri とします。半径は mm、A は mm²、J は mm⁴ です。

## 断面積とねじり定数

\\[ A = \pi (r^2 - r\_i^2) \\]

\\[ J = \frac{\pi}{2} \cdot (r^4 - r\_i^4) \\]

<div class="impl-ref">

**実装参照**：`SectionShape::{calc_area, calc_j}`（`crates/sepika-core/src/section_shape/properties.rs`）。

</div>
