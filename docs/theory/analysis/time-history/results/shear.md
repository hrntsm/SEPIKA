# 層せん断力（慣性力ベース）

[層応答の集計](../story-response.md)の項目一覧

節点慣性力ベクトル \\( f\_{\text{abs}} = M \cdot \ddot{u} + \ddot{x}\_g \cdot M \cdot r \\)
（\\( \ddot{u} \\) は相対加速度ベクトル、\\( \ddot{x}\_g \\) は地動加速度、\\( M \cdot \ddot{u} \\)
は疎行列ベクトル積）の**当該方向の並進自由度成分のみ**を、当該層以上に属する節点について
集計し、符号を反転した値です。

\\[ Q\_i = -\sum\_{j \geq i} \sum\_{\text{dof} \in \text{階} j \text{ の並進自由度}} f\_{\text{abs, dof}} \\]

一貫質量行列では \\( M \\) が並進・回転自由度間の連成項を持ちますが、これは疎行列ベクトル積
\\( M \cdot \ddot{u} \\) の並進成分の中に既に正しく反映されているため、回転自由度そのものを
集計へ含める必要はありません（回転自由度の加速度に地動加速度 \\( \ddot{x}\_g \\) を直接
加算することもしません）。

どの階にも属さない節点（基礎レベルの自由節点等）の並進自由度は、
Z 座標が最も近い階（階の代表 Z＝所属節点の平均 Z）に計上します。最下層の \\( Q\_1 \\) は
全並進自由度の慣性力の総和（ベースシア）に一致します。

<div class="impl-ref">

**実装参照**　`crates/sepika-solver/src/dynamic/timehistory/recording.rs`、`crates/sepika-solver/src/dynamic/timehistory/result.rs`。

</div>
