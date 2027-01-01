# 質量比例・初期剛性比例

[減衰](../04_減衰.md)の項目一覧

1 次の基準円振動数 \\( \omega_{1e} \\) で減衰比 \\( h_1 \\) を指定する場合、質量比例は次となります。

\\[ a_0=2h_1\omega_{1e}, \qquad C=a_0 M, \qquad h(\omega)=h_1\frac{\omega_{1e}}{\omega} \\]

初期剛性比例は次となります。

\\[ a_1=\frac{2h_1}{\omega_{1e}}, \qquad C=a_1 K_e, \qquad h(\omega)=h_1\frac{\omega}{\omega_{1e}} \\]

<div class="impl-ref">

**実装参照**　`crates/sepika-solver/src/dynamic/damping.rs`。

</div>
