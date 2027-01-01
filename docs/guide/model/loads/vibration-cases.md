# 振動荷重ケースとの違い

節点荷重や部材荷重には静的な荷重ケースを使います。

[振動荷重ケース](../../results/result-tree/cases.md)は時刻歴応答解析の波形と応答を対応付けます。加振方向、線形・非線形の区別、質点系では次元も記録します。

<div class="impl-ref">

**実装参照**　`crates/sepika-core/src/model/vibration.rs`、`crates/sepika-app/src/app/vibration.rs`。

</div>
