# Rs・Reの算定不能条件

設計画面とレポートCSVでは、Rsに選択方向の専用解析、Reに両方向の地震結果とAi荷重の合力位置が必要です。現在のモデルと結果の計算条件・計算契約が一致することも確認します。必要な結果の欠落、入力の不一致、解けない架構、要素の負担水平力を特定できない切断条件、演算不能などがある場合は、結果を保留して理由を表示します。選択方向の通常解析が有効であれば、Reを算定できない場合も層間変形角は表示できます。

Reには有限な偏心距離と正の有限な弾力半径が必要です。偏心距離0で弾力半径が正の場合のRe=0は有効な値です。Rsまたは設計用Reを算定できなければ、その階のFes、Qunおよび合否は保留します。

通常の直交架構として扱う場合でも、軸・芯が切断面に届かず作用位置を定められないとき、両方向で層切断面の部材が一致しないとき、直交方向の負担水平力が数値誤差の範囲を超えるとき、または負の方向別水平剛性が現れるときは、設計用Reを保留します。

<div class="impl-ref">

**実装参照**：層指標の算定は `compute_story_metrics`（`crates/sepika-design-jp/src/secondary/story_metrics.rs`）、形状係数と必要保有水平耐力の算定は `StoryShape` と `required_capacity_n`（`crates/sepika-design-jp/src/secondary/holding_capacity.rs`）、GUI・CSVの集計は `sepika_app::summary::seismic_story_metrics`（`crates/sepika-app/src/summary.rs`）、並進架構の専用解析は `add_seismic_responses`（`crates/sepika-job/src/parallel_seismic.rs`）、Ai地震層せん断力の合力位置は `seismic_layer_resultants`（`crates/sepika-solver/src/statics/analysis/seismic.rs`）、偏心率は `evaluate_story_eccentricity`（`crates/sepika-design-jp/src/secondary/story_eccentricity.rs`）、剛床の方向間連成の同定は `evaluate_story_rigidities`（`crates/sepika-design-jp/src/secondary/story_rigidity.rs`）。

</div>
