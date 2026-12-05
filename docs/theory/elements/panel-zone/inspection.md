# 諸元の確認

[仕口パネル要素](../06_パネルゾーン.md)の項目一覧

生成された仕口パネル要素の寸法（\\( d_c,d_b,t_p \\)）・実効体積 \\( V_e \\)・せん断剛性 \\( K_s,K_w \\) は、準備計算タブの「仕口パネル」で柱強軸・弱軸の2行として確認できます。3D の位置は[モデル化ビュー](../../../guide/results/07_モデル化の表示.md)で確認できます。

<div class="impl-ref">

**実装参照**：準備計算での仕口パネルの一覧は `sepika_app::prep_view::panel_zone_section`（`crates/sepika-app/src/prep_view.rs`）を参照してください（[仕口パネル](../../../guide/preparation/06_仕口パネル.md)）。

</div>
