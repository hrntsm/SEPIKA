# 諸元の複写と編集の反映範囲

[制振ダンパーの項目一覧](../02_制振ダンパー.md)

プリセットは諸元を複写するための定義です。部材は割当て時点の値を個別に保持します。

| モデルに加えた変更 | 部材の諸元 |
|---|---|
| プリセットを更新・削除 | 割当て済みの値を保持 |
| 特定の部材の諸元を変更 | その部材だけに反映 |
| ダンパー部材を削除 | その部材の諸元も削除。番号が変わった部材は各自の値を保持 |
| 部材の削除を取り消す | 削除した部材とその諸元を復元 |

リリーフ条件も複写する諸元に含まれます。既存部材に変更を反映するには、その部材が保持する諸元の更新が必要です。

<div class="impl-ref">

**実装参照**　`crates/sepika-edit/src/section_material/damper_def.rs`、`crates/sepika-edit/src/section_material/element_assign.rs`、`crates/sepika-edit/src/node_member.rs`。

</div>
