# 耐震壁の応力図

[応力図の表示と変形の重ね表示](../03_応力図への変形の重ね表示.md)の項目一覧

壁エレメントの応力図は、モデル化図と同じ**壁柱**（上下辺中点を結ぶ仮想中央柱）を
材軸として描きます（[壁エレメントモデル](../../../theory/elements/05_壁エレメントモデル.md)）。
四隅節点の先頭 2 点を結んだ下辺大梁とは一致しません。張り出し面・符号規約は線材と
同じです。壁柱の幾何を取れない壁は応力図を描きません。

<div class="impl-ref">

**実装参照**：`sepika_app::viewer::diagram`（`crates/sepika-app/src/viewer/diagram.rs`）、`sepika_app::viewer::controls::view_controls`（`crates/sepika-app/src/viewer/controls.rs`）。

</div>
