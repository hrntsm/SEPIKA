# 材端の曲げモーメントと回転角（M–θ）

[増分解析のヒンジ記録に戻る](../09_ヒンジ図の表示.md)

同じ端、曲げ面、確定ステップで曲げモーメント（N·mm）と回転角（rad）を対応させます。回転角はモデルによって異なります。

| 解析モデル | 比較する回転角 |
| --- | --- |
| 独立回転ばね | 強軸の端ばねの変形。弦からの材端回転から可撓梁の材端回転を引いた追加角 |
| 鋼材端の N–M 連成ばね、ファイバー | 選んだ曲げ面の弦からの材端回転 |

## SEPIKA の記録と骨格

独立回転ばねの初期勾配を \\(S\\)（N·mm/rad）とすると、追加角と履歴則に渡す総角の関係は次のとおりです。

\\[ \theta_{\mathrm{total}}=\theta_{\mathrm{add}}+\frac{M}{S} \\]

骨格と応答を比較するときは[同じ回転角の定義](../../../theory/nonlinear/nonlinear-beam/end-spring.md#ばねの変形と局所釣合い)を使います。ファイバーでは応答経路を確認します。

材端力と切断面の曲げは符号の規約が異なります。[部材応答履歴の記録](../../../theory/analysis/pushover/member-history.md)を参照してください。

<div class="impl-ref">

**実装参照**　`crates/sepika-solver/src/nonlinear/pushover/types.rs`、`crates/sepika-element/src/factory/hinge_view.rs`。

</div>
