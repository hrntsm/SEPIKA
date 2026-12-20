# 断面が未割当の床は解析前チェックで止まる

[床の断面と自重](../08_床の断面と自重.md)の項目一覧

断面が未割当の床、および断面に主材料が割り当てられていない床があるモデルは、準備計算の
モデル整合性チェックと解析前チェックが**エラーで停止**します。
床の自重が算定できないまま解析へ進むと、長期荷重が過小なまま応力が出るためです。

既定の板厚 150 mm やコンクリート Fc21 で補うことはしません。
根拠のない数値で床の重量を作ると、入力し忘れたことに気づけないまま設計が進みます。

<div class="impl-ref">

**実装参照**：`crates/sepika-solver/src/statics/analysis/precheck.rs`。

</div>

床の自重・検定に使う厚さは、割り当てた床断面の板厚です。矩形RC大梁の[スラブ取付き](../../elements/beam/slab-width.md)は別に指定します。版なしの明示と未設定・未解決を区別します。

<div class="impl-ref">

**実装参照**：`crates/sepika-element/src/frame/beam/stiffness_factors.rs`。

</div>
