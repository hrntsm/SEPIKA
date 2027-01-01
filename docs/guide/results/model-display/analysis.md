# 解析種別によるモデル化の違い

[準備後のモデルの読み方に戻る](../07_モデル化の表示.md)

「準備後のモデル」は線形応力解析用の表示です。次の区別は、共通の計算機能で別の解析種別の記録を読む場合にも必要です。

| 解析種別 | 柱・大梁の扱い |
| --- | --- |
| 線形静的 | 非線形解析方式の指定によらず弾性 |
| 増分 | 部材別の[非線形解析方式](../../../theory/nonlinear/nonlinear-beam/settings.md)と接続などの適用条件による |
| 非線形時刻歴 | 時刻歴の方式・接続・質量の条件を別に確認 |

## SEPIKA の判定で確認すること

- 断面や接続の入力だけで採用方式を推定せず、対象解析の準備計算の判定と診断を確認します。方式の判定ができても実際の応力状態まで確認したことにはなりません。
- RC 梁の逆対称基準では、その設定で有効な長期荷重だけを使います。長期荷重を考慮する増分解析で長期架構用組合せが特定できなければ適用可否は未確認です。
- [RC 置換壁の側柱](../../../theory/nonlinear/nonlinear-wall/side-columns.md)は、壁法線回りの解放と併用できる方式に限ります。壁単体の伝達力と側柱を含む壁系の応答は集計範囲が異なります。
- RC 壁の正負の非線形せん断耐力は、その解析で採用した値を確認します。入力変更前の結果や弾性表示からは決まりません。[初期 Qu の静的一次参照](../../../design/ultimate/08_02_RC壁の初期耐力に用いる静的一次参照.md#初期quの静的一次参照)で適用条件を確認します。

<div class="impl-ref">

**実装参照**　`crates/sepika-desktop/src/scene/prepared.rs`、`crates/sepika-job/src/prepare.rs`、`crates/sepika-element/src/factory/springs.rs`、`crates/sepika-solver/src/nonlinear/wall_reference.rs`。

</div>
