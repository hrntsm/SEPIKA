# 立体図での利用

<a id="3d-ビューでの利用"></a>

[通り芯](../01_通り芯.md)の項目一覧

立体図の作図では、X・Y 方向の通り芯の交点と構造最下端・各階 SL を組み合わせた格子点を使えます。

- スナップが自動または格子点のとき、描画範囲に投影される格子点を候補にします。作業平面の指定によって候補を絞ります。
- [背景のグリッド](../grid-snap/display.md)の表示を変えても、格子点の座標は変わりません。

対象になる通りの向きと重なる格子線の扱いは、[格子点とスナップ](../grid-snap/snap.md) を参照してください。

<div class="impl-ref">

**実装参照**　`crates/sepika-core/src/frame_gen.rs`、`crates/sepika-desktop/src/scene/snapping.rs`、`crates/sepika-desktop/src/cad.rs`。

</div>
