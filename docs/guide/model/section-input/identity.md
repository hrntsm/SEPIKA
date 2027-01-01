# 断面符号と階の重複

[断面の符号と階](../02_断面の符号と階.md) の項目一覧

SEPIKAでは、**符号と階の組合せ**で断面を区別します。断面の形状や材料が違っても、同じ組合せは登録できません。

| 先に登録した断面 | 追加する断面 | 結果 |
|---|---|---|
| 3階 C2 | 3階 C2 | 重複 |
| 3階 C2 | 2階 C2 | 登録可 |
| 3階 C2 | 3階 C3 | 登録可 |
| 階なし C2 | 階なし C2 | 重複 |
| 階なし C2 | 3階 C2 | 登録可 |

断面の新規登録で「同じ符号と階が登録されています」と表示されたら、符号か登録階を変更します。既存の断面を変更する場合は、[断面の設定](../02_断面の符号と階.md)で対象の断面を開きます。

<div class="impl-ref">

**実装参照**　`crates/sepika-core/src/model/section.rs`、`crates/sepika-desktop/src/editing/sections.rs`、`crates/sepika-edit/src/section_material/section.rs`。

</div>
