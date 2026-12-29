# 荷重の名称

節点荷重・部材荷重には、それぞれ名称を付けられます。
「機器荷重」「外壁の仕上げ荷重」のように書いておくと、あとからその荷重が何であったかを
たどれるようになります。

名称は未入力でもかまいません。「機器荷重」などの表示名とは別に、手入力か準備計算による生成かを荷重の生成元で区別します。

<div class="impl-ref">

**実装参照**：`crates/sepika-core/src/model/load.rs`、`crates/sepika-desktop/src/editing/loads.rs`。

</div>
