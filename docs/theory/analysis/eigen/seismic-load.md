# 地震荷重（Ai 分布）との連携

[固有値解析](../03_固有値解析.md)の項目一覧

「地震力条件」の「固有値（地震力未対応）」を選ぶと、[標準EX・EY](../../../guide/preparation/02_地震力_Ai分布.md)は未算定になります。

固有値解析の結果があっても、精算の適用条件や根拠、振動特性係数Rtの下限を確認して周期を採用する処理はありません。

既定の略算は告示の式 \\(T=h(0.02+0.01\alpha)\\) を用います。質点系の初期剛性は同じ略算Ai水平力分布の弾性静的応答に合わせます。固有周期の厳密な一致は条件に含みません。

<div class="impl-ref">

**実装参照**　質量入力の検証は `ValidatedMassAssembly::for_linear_dynamics`（`crates/sepika-solver/src/common/assemble.rs`）、固有値とモードの算定は `sepika_solver::dynamic::eigen`（`crates/sepika-solver/src/dynamic/eigen/mod.rs`）が扱います。

</div>
