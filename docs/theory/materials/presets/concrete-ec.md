# コンクリート Ec の扱い

[標準材料（プリセット）一覧](../04_標準材料一覧.md)の項目一覧

標準の普通コンクリートは、[コンクリートのヤング係数 Ec の式](../../sections/04_コンクリートのヤング係数_Ec.md)で求めます。Ec に使う気乾単位体積重量 \\(\gamma_C\\) と、自重・質量に使う \\(\gamma_{RC}\\) は [材料別の表](concrete.md)を参照してください。

- **SEPIKA 標準**　表入力では E を変更できません。
- **物件固有の材料**　[登録時](../../../guide/model/table-edit/direct-entry.md)に E を指定します。標準名は使えません。入力した物性は OVIKA に保存して再読込できます。

非線形断面のコンクリートファイバーは材料のヤング係数を初期接線に用います。詳細は[一軸材料構成則](../../nonlinear/01_一軸材料構成則.md)を参照してください。

<div class="impl-ref">

**実装参照**　`crates/sepika-core/src/section_shape/material.rs`、`crates/sepika-core/src/standard_material.rs`。

</div>
