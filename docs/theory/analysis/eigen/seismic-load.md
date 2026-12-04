# 地震荷重（Ai 分布）との連携

[固有値解析](../03_固有値解析.md)の項目一覧

地震力の「精算（固有値解析）」による周期採用は未対応です。固有値結果があっても、精算の適用条件・証拠とRt下限を確認する採用経路がないため地震力生成を停止します。既定の略算は告示の式 \\(T=h(0.02+0.01\alpha)\\) を用います。質点系の初期剛性は同じ略算Ai水平力分布の弾性静的応答へそろえ、固有周期の厳密一致や未実装の精算採用を条件にしません。

<div class="impl-ref">

**実装参照**：質量入力の検証は `ValidatedMassAssembly::for_linear_dynamics`（`crates/sepika-solver/src/common/assemble.rs`）、固有値とモードの算定は `sepika_solver::dynamic::eigen`（`crates/sepika-solver/src/dynamic/eigen/mod.rs`）が扱います。

</div>
