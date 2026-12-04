# モデル化図の床板・壁版

[床板・壁版の表示](../15_床板・壁版の表示.md)の項目一覧

モデル化図（[モデル化の表示](../07_モデル化の表示.md)）だけは、本節の書式ではなく解析モデル
分類ごとの色で壁版を描きます。
壁エレメントにならない壁版は、周辺部材へ剛性算入される「フレーム内雑壁(周辺部材へ剛性算入)」と、
算入対象外の「剛性算入なしの壁版」に描き分けます。分類は剛性算入の有無を表し、荷重の有無とは別です。

<div class="impl-ref">

**実装参照**：`sepika_app::viewer::scene`（`crates/sepika-app/src/viewer/scene.rs`）、`sepika_app::viewer::pick`（`crates/sepika-app/src/viewer/pick.rs`）。

</div>
