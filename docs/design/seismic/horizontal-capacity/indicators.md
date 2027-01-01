# 個別指標と耐力比較の関係

[保有水平耐力の判定](../01_保有水平耐力の判定.md)の項目一覧

層間変形角・Rs・Reは一次地震解析から読む建物指標です。[Fes](../irregularity/index.md)はRs・Reから、[Ds](../02_構造特性係数_Ds.md)は部材種別・群種別・同じDs採用点の負担率から求めます。Quは別途選定する保有耐力比較用の評価点の力です。

弾性指標を表示できることや、部材の候補種別を得られることだけでは、建物全体の合否の保留は解除されません。RC造の[非崩壊階の設計用DsとQun](ds-qu.md#非崩壊階の設計用ds)には、最初の崩壊時点の応力を使います。

<div class="impl-ref">

**実装参照**　`crates/sepika-design-jp/src/secondary/story_metrics.rs`、`crates/sepika-design-jp/src/secondary/holding_capacity.rs`。

</div>
