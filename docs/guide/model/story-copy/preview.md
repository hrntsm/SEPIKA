# 実行前の見込み

[複製先と項目](selection.md)を選んだら、Enter で見込みを表示します。この段階では入力は変わりません。

1. 伏図と一覧で対象の階・部材を照合します。新設候補は緑、一覧で選んだ候補は橙で示します。
2. 削除・解除、共有断面の使用箇所、保留の理由を確認します。特に、複製元が「版なし」の場合は「値を更新」でも対応先の床板が消えます。
3. もう一度 Enter を押すと確定します。確定後は Ctrl＋Z で今回の複製を全階まとめて取り消せます。

[階と部材の対応](mapping.md)・[断面の扱い](sections.md)・[荷重の扱い](loads.md)も確認してください。

<div class="impl-ref">

**実装参照**　`crates/sepika-desktop/src/editing/batch.rs`、`crates/sepika-desktop/src/ui/batch.rs`。

</div>
