# 全区間の実行と完了結果の保存

立体・質点系とも、時刻歴は入力波形の先頭から終端まで実行します。解析の途中状態を保存したり、途中から再開したりすることはできません。
完了した結果は通常のプロジェクト（`.ovika`）に保存できます。保存・再利用の条件は[保存結果の計算契約と再実行](../../../guide/files/formats/project/results.md)を参照してください。

<div class="impl-ref">

**実装参照**：`sepika_solver::dynamic::timehistory`（`crates/sepika-solver/src/dynamic/timehistory/mod.rs`）と `sepika_job::compute`（`crates/sepika-job/src/compute.rs`）が立体時刻歴の入口です。

</div>
