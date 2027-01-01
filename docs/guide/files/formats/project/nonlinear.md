# 非線形解析方式の保存

[OVIKA — SEPIKA Project File](../01_プロジェクト形式_ovika.md)の項目一覧

入力モデルの `elements` では、柱・大梁を `kind: "Beam"` とし、`force_regime` に `"Fiber"`（ファイバー）または `"ConcentratedSpring"`（材端集中ばね）を指定します。

`force_regime` を省略すると柱はファイバー、梁は材端集中ばねです。用途別の既定は省略したまま保存し、明示指定はそのまま保存します。指定値が二択のどちらでもない場合は、読込を拒否します。

用途による既定値と適用条件は[非線形解析方式の指定](../../../../theory/nonlinear/nonlinear-beam/settings.md)を参照してください。

<div class="impl-ref">

**実装参照**　`crates/sepika-core/src/model/element.rs`。

</div>
