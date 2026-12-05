# 解析骨格と断面表示

[部材履歴則の設定と集中ばね履歴則](../02_部材履歴則.md)の項目一覧

材端集中ばねの骨格と接続条件は[非線形梁要素](../nonlinear-beam/end-spring.md)、RC梁の採用式は[RC部材の非線形復元力特性](../05_RC_部材_非線形復元力特性.md)を正とします。参考 M–φ／M–θ と実解析応答の違いは[ファイバー断面](../03_ファイバー断面.md)を参照してください。

<div class="impl-ref">

**実装参照**：`sepika_core::model::hysteresis`（`crates/sepika-core/src/model/hysteresis.rs`）、`sepika_material::hysteresis`（`crates/sepika-material/src/hysteresis/mod.rs`）、材端ばねの生成条件は `sepika_element::factory::springs`（`crates/sepika-element/src/factory/springs.rs`）。

</div>
