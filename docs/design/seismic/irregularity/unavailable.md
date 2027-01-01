# Rs・Reの算定不能条件

| 指標 | 必要な結果・入力 |
|---|---|
| Rs | 選択方向の並進解析、または柱平均を使う通常解析 |
| Rsに雑壁を別途加算 | 上記に加え、両方向で有効な剛性集計 |
| Re | 両方向の地震静的解析結果と指定した重心位置 |
| 層間変形角 | 選択方向の通常解析。Reが未算定でも表示可能 |

現在のモデルと解析結果の計算条件・計算方法の一致も確認します。次の場合は該当する結果を保留し、理由を示します。

- 必要な結果の欠落や入力の不一致がある。
- 架構を解けない、または切断条件から要素の負担水平力を特定できない。
- 必要な演算が成立しない。

Reには有限な偏心距離と正の有限な弾力半径が必要です。偏心距離0で弾力半径が正の場合のRe=0は有効な値です。Rsまたは設計用Reを算定できなければ、その階のFes、Qunおよび合否は保留します。

並進解析では、筋かいの有無や方向間連成の可能性だけで設計用Reを保留しません。[Warn の意味](eccentricity-ratio.md#方向間連成があるときの-warn)を確認してください。

軸・芯が切断面に届かず作用位置を定められないとき、両方向の層切断面の部材が一致しないとき、並進層間変位がゼロのとき、負の方向別水平剛性が現れるときは保留します。

<div class="impl-ref">

**実装参照**

- 方立て壁・別途加算　`crates/sepika-design-jp/src/secondary/opening_piers.rs`、`crates/sepika-design-jp/src/secondary/additional_walls.rs`
- 長期軸力重心・地震層せん断力の合力位置　`crates/sepika-design-jp/src/secondary/eccentricity_analysis.rs`、`crates/sepika-solver/src/statics/analysis/seismic.rs`
- 並進架構の解析・剛床の方向間連成　`crates/sepika-job/src/parallel_seismic.rs`、`crates/sepika-design-jp/src/secondary/story_rigidity.rs`
- 偏心率・層指標の算定　`crates/sepika-design-jp/src/secondary/story_eccentricity.rs`、`crates/sepika-design-jp/src/secondary/story_metrics.rs`
- 形状係数と必要保有水平耐力　`required_capacity_n`（`crates/sepika-design-jp/src/secondary/holding_capacity.rs`）
- 層指標の集計　`seismic_story_metrics`（`crates/sepika-app/src/summary.rs`）

</div>
