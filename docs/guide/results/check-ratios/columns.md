# 検定位置と項目別の内訳

[検定比の表示に戻る](../06_検定比の表示.md)

部材を選び、部材詳細図の検定位置ごとに組合せと項目を読みます。

1. [大梁・柱の指定断面](../../../design/allowable/basis/locations.md#大梁柱の指定断面)で i 端・中央・j 端や取付点の位置を確かめます。
2. 同じ位置の各組合せで、どの検定項目が最大かを確認します。集中荷重の左右で曲げとせん断が別々の側になる場合があります。
3. [計算書の根拠](../../preparation/report-figures.md#計算根拠の追い方)で作用値、許容値、採用した係数を確認します。

例えば、同じ断面で曲げ 0.82、せん断 1.13、付着 0.44 が得られ、ほかに検定項目がなければ、最大はせん断の 1.13 です。

[RC 柱の長期せん断](../../../design/allowable/02_04_RC柱のせん断検定.md#長期せん断の検定位置)は各指定断面で判定します。**指定断面間の最大値まで確認したことにはなりません。**

<div class="impl-ref">

**実装参照**　`crates/sepika-desktop/src/ui/ratios.rs`、`crates/sepika-app/src/app/ratio_preview.rs`、`crates/sepika-design-jp/src/design_position.rs`。

</div>
