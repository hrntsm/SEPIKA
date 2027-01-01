# ティモシェンコ梁の弾性剛性行列

[ティモシェンコ梁要素（12×12）](../01_ティモシェンコ梁要素.md)の項目一覧

以下の \\( L \\) は両端固定の剛性を組む長さを表し、剛域または仕口パネル要素分のオフセットがあれば可撓長 \\( L\' = L - \lambda\'\_i - \lambda\'\_j \\)、なければ節点間長そのものです（軸剛性のみ [剛域](rigid-zone.md)の補正で \\( EA/L \\)（節点間長基準）へ戻します）。

**算定式**

せん断パラメータ:

\\[ \varphi\_z = \frac{12 \cdot E \cdot I\_z}{G \cdot A\_{s,y} \cdot L^2} \\]

\\[ \varphi\_y = \frac{12 \cdot E \cdot I\_y}{G \cdot A\_{s,z} \cdot L^2} \\]

これらの式は \\( E,G,I\_y,I\_z,L,A\_{s,y},A\_{s,z}>0 \\) の有限値を定義域とします。単位は[梁要素の記号表](../01_ティモシェンコ梁要素.md)のとおりで、\\( \varphi\_z,\varphi\_y \\) は無次元です。各曲げ面で \\( E,G,I,L \\) を固定すると、\\( A\_s\to+\infty \\) で \\( \varphi\to0 \\) となり Euler–Bernoulli 梁に一致します。\\( A\_s=0 \\) は定義域外で、解析前に入力エラーとします（[入力条件と極限](../../sections/03_せん断有効断面積_As.md#as--0-は入力エラー)）。

曲げ係数:

\\[ a\_z = \frac{E \cdot I\_z}{(1+\varphi\_z) \cdot L^3} \\]

\\[ a\_y = \frac{E \cdot I\_y}{(1+\varphi\_y) \cdot L^3} \\]

軸・ねじりの 2×2 ブロック（自由度 \\( [\\,\cdot\_i,\\,\cdot\_j\\,] \\)）:

\\[ K\_{\text{axial}} = \frac{EA}{L}\begin{bmatrix} 1 & -1 \\\\ -1 & 1 \end{bmatrix}, \qquad K\_{\text{tors}} = \frac{GJ}{L}\begin{bmatrix} 1 & -1 \\\\ -1 & 1 \end{bmatrix} \\]

z 軸まわり曲げ（強軸側・xy 面）の 4×4 ブロック（自由度 \\( [\\,u\_{y,i},\\,r\_{z,i},\\,u\_{y,j},\\,r\_{z,j}\\,] \\)）:

\\[ K\_{xy} = \begin{bmatrix}
12 a\_z & 6 a\_z L & -12 a\_z & 6 a\_z L \\\\
6 a\_z L & (4+\varphi\_z) a\_z L^2 & -6 a\_z L & (2-\varphi\_z) a\_z L^2 \\\\
-12 a\_z & -6 a\_z L & 12 a\_z & -6 a\_z L \\\\
6 a\_z L & (2-\varphi\_z) a\_z L^2 & -6 a\_z L & (4+\varphi\_z) a\_z L^2
\end{bmatrix} \\]

y 軸まわり曲げ（弱軸側・xz 面）の 4×4 ブロック（自由度 \\( [\\,u\_{z,i},\\,r\_{y,i},\\,u\_{z,j},\\,r\_{y,j}\\,] \\)）です。並進-回転結合項の符号が xy 面と逆になります（回転 \\( r\_y \\) の向きによる規約）:

\\[ K\_{xz} = \begin{bmatrix}
12 a\_y & -6 a\_y L & -12 a\_y & -6 a\_y L \\\\
-6 a\_y L & (4+\varphi\_y) a\_y L^2 & 6 a\_y L & (2-\varphi\_y) a\_y L^2 \\\\
-12 a\_y & 6 a\_y L & 12 a\_y & 6 a\_y L \\\\
-6 a\_y L & (2-\varphi\_y) a\_y L^2 & 6 a\_y L & (4+\varphi\_y) a\_y L^2
\end{bmatrix} \\]

<div class="impl-ref">

**実装参照**　`sepika_element::frame::beam::BeamElement::local_stiffness_raw`（`crates/sepika-element/src/frame/beam/stiffness.rs`）が算定します。

</div>

せん断有効断面積の算定条件は[せん断有効断面積](../../sections/03_せん断有効断面積_As.md)を参照してください。
