# ダンパー総重量を確認する

ダンパー総重量の指定がある物件では、「荷重」の「自重条件」で対象部材と置換重量（kN）を確認します。Windows 版・Web 版の「付加重量」では、この総重量の新規登録や変更はできません。

- 例えば総重量 20,000 N の記録は 20 kN と表示されます。
- 総重量には、その部材としてモデル化した範囲の装置、支持部、被覆、仕上げなどを含めます。別部材で扱う支持部との重複に注意します。
- 制振ダンパーで重量を見込まない設定は 0 N の明示です。指定の欠落とは区別します。

[重量の置換範囲と質量への換算](../../../theory/loads/seismic-weight/damper.md)を確認し、準備計算後に DL と階重量を照合してください。

<div class="impl-ref">

**実装参照**　`crates/sepika-desktop/src/ui/build/weights_panel.rs`、`crates/sepika-load/src/story_gen/self_weight_calc.rs`。

</div>
