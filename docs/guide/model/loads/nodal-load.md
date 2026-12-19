# 節点荷重の入力と対象の選択

荷重を追加・編集するとき、対象の節点・部材は**3D ビューでクリックして選びます**。
実務規模のモデルでは節点も部材も数百を超え、ID を並べた一覧からでは目的のものを選べません。

入力ダイアログの「3D で選択」を押すと、入力中の内容を保ったままダイアログが閉じ、選択待ちに
入ります。3D ビューでクリックすると対象が仮選択され、Enter で確定するとダイアログへ戻るため、
確定する前であれば何度でもクリックし直して選び直せます。
選択そのものをやめる場合は Esc を押してください。

3D ビューが表示されないタブ（結果・設計・レポート）で荷重の追加を選んだ場合は、モデルタブへ
自動的に切り替わります。節点荷重では、あらかじめ節点を選択していればそれが初期値になります。

選択待ちの間もモデルの編集や undo は行えるため、確定時に対象が存在するかを確認します。
編集の場合は、ダイアログを開いた時点の内容と一致するかも確認し、別の荷重に変わっていれば
エラーとして選び直しを促します。

<div class="impl-ref">

**実装参照**：部材荷重の対象判定は `sepika_core::model::ElementData::is_member_load_target`（`crates/sepika-core/src/model/element.rs`）、3D ビューのクリックによる候補の選択は `sepika_gui::viewer::pick::{pick_nearest_node, pick_nearest_member}`（`crates/sepika-gui/src/viewer/pick.rs`）が画面距離から行い、仮選択の保持と Enter／Esc の確定・取消は `sepika_gui::load_editor::LoadEditor`（`crates/sepika-gui/src/load_editor.rs`）が行います。

</div>

節点荷重の成分・単位と加算は[節点荷重](../../../theory/loads/07_荷重の入力.md#節点荷重)を参照してください。
