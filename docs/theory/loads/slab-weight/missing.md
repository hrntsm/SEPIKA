# 断面が未割当の床は解析前チェックで止まる

[床の断面と自重](../08_床の断面と自重.md)の項目一覧

断面が未割当の床、および断面に主材料が割り当てられていない床があるモデルは、準備計算の
モデル整合性チェックと解析前チェックが**エラーで停止**します。
床の自重が確定できず、長期荷重を生成できないためです。

既定の板厚 150 mm やコンクリート Fc21 で補うことはしません。

<div class="impl-ref">

**実装参照**　`crates/sepika-solver/src/statics/analysis/precheck.rs`。

</div>

床の自重・検定に使う厚さは、割り当てた床断面の板厚です。矩形RC大梁の[スラブ取付き](../../elements/beam/slab-width.md)は別に指定します。版なしの明示と未設定・未解決を区別します。

<div class="impl-ref">

**実装参照**　`crates/sepika-element/src/frame/beam/stiffness_factors.rs`。

</div>
