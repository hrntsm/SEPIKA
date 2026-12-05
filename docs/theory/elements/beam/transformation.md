# 全体座標系への変換

[ティモシェンコ梁要素（12×12）](../01_ティモシェンコ梁要素.md)の項目一覧

局所 12×12 剛性を全体座標へ回します。フレーム要素は \\( e\_x = (p\_j - p\_i)/L \\) とし、参照ベクトルを直交化して \\( e\_y,\\,e\_z \\) を構成します（詳細は [座標変換](../08_座標変換.md)）。

\\[ K\_{\text{global}} = R^{T} \cdot K\_{\text{local}} \cdot R \\]

\\( R \\) は 3×3 方向余弦を 4 ブロック並べた 12×12 のブロック対角行列です。

<div class="impl-ref">

**実装参照**：`sepika_element::transform`（`crates/sepika-element/src/transform.rs`）です。

</div>
