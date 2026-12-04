# 振動荷重ケースとの違い

ナビゲータには、静的な荷重ケースとは別に **振動荷重ケース** があります。
時刻歴応答解析（立体）と質点系時刻歴を実行したときにだけ登録され、波形・加振方向・
線形/非線形（質点系では次元も）を表します。
節点荷重や部材荷重を載せる入れ物ではないため、本節の荷重入力の対象外です。
ツリーの見方とクリック時の表示切替は
[ナビゲータの解析結果ツリー](../../results/14_ナビゲータの解析結果ツリー.md)
を参照してください。

<div class="impl-ref">

**実装参照**：`sepika_core::model::{VibrationCase, LumpedVibrationCase}`（`crates/sepika-core/src/model/vibration.rs`）が波形・加振方向・線形／非線形（質点系は次元も）を保持し、ナビゲータの表示は `sepika_app::app::App::nav_vibration_cases`（`crates/sepika-app/src/app/nav_vibration.rs`）が行います。

</div>
