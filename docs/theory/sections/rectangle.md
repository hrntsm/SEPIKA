# 中実矩形の断面性能

矩形RCの断面積と強軸まわりの断面二次モーメントを示します。幅 b、せい d の単位は mm、A は mm²、Iy は mm⁴ です。

\\[ A = b \cdot d \\]

\\[ I\_y = \frac{b \cdot d^3}{12} \\]

## 矩形ねじり定数

通常の中実矩形断面のねじり定数 J は、Saint-Venant の一様自由ねじりを対象とする次の近似式で算定します。
そり拘束による付加抵抗を含む定数ではありません。

**算定式**：
\\[ J = \frac{b^3 h}{16} \left[ \frac{16}{3} - 3.36 \frac{b}{h} \left( 1 - \frac{1}{12} \left( \frac{b}{h} \right)^4 \right) \right] \\]
（\\( b = \text{短辺} \\)、\\( h = \text{長辺} \\)、ともに mm、\\( 0<b\le h \\)）。
入力の幅・せいの大小によらず、短辺を b、長辺を h に割り当てるため、辺長比は \\( 0<b/h\le1 \\) です。

採用式の係数3.36および1/12について、原典の書名・版・式番号・掲載位置は未特定です。
この辺長比の全域について、厳密級数解や実験値に対する誤差の大きさと符号は未確認であり、確認済みの精度範囲はありません。
正方形を含めた数値精度や、安全側であることを保証するものではありません。

<div class="impl-ref">

**実装参照**：`sepika_core::section_shape::geometry::rect_torsion_j`（`crates/sepika-core/src/section_shape/geometry.rs`）が算定します。

</div>
