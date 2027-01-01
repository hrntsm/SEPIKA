# 入力変更と地震力の更新

[地震力](../01_地震力.md)の項目一覧

地震力は現在の入力から確定した階重量を使います。材料密度・床仕上げ・地震用積載などを編集した後も、
解析実行前に重量と EX・EY を一括更新します。

重量や周期が古い場合は旧値と新係数を混成せず、
旧自動水平力を両方向とも使用不可にして原因を示します。通常の手入力荷重は保持します。
算定と構造解析の準備は独立し、Ai・Ci・Qi・Pi の算定に剛性行列の組立は不要です。

<div class="impl-ref">

**実装参照**　`crates/sepika-job/src/weight_preparation.rs`、`crates/sepika-app/src/app/preparation.rs`。

</div>
