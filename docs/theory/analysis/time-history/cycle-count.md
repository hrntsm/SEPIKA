# 代表応答波形の繰返し計数

結果タブ「時刻歴」の波形表示では、選択した節点変位・ベースシア・最上階の層間変形角に対し、レインフロー計数（ASTM E1049-85 3 点法）による等価繰返し数と最大振れ幅を表示します。全サイクルを1回、半サイクルを0.5回として合計し、振れ幅は山と谷の差で、単位は選択した応答と同じです。これは代表応答波形の繰返しの指標です。

<div class="impl-ref">

**実装参照**：`sepika_solver::rainflow::rainflow_summary`（`crates/sepika-solver/src/rainflow.rs`）と `waveform_panel`（`crates/sepika-gui/src/time_history_view.rs`）が計数・表示します。

</div>
