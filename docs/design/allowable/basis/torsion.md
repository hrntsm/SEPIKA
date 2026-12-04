# 材軸ねじりの対象範囲

[許容応力度・部材検定](../index.md)の項目一覧

RC・Sの部材検定では、純ねじりとねじりを含む組合せの応力度・耐力・検定比を算定しません。解析のねじりモーメント Mx は断面力です。応力図と既存の断面力出力では、検定のために省略したりゼロへ置き換えたりしません。

通常検定では、Mx が非零、または欠落している位置に対象外の理由を示します。ねじりなしを適用条件とする検定式で許容値以下とは判定しません。細長比などの構造規定や、他の断面力から独立に確定した許容値超過は、対象外の理由とともに示します。必要なねじりの照査は別途行ってください。[部材の終局検定](../../ultimate/07_終局検定の統括.md)も材軸ねじりは対象外です。

時刻歴応答に対する断面検定は行いません。[時刻歴応答の表示](../../../guide/results/10_時刻歴アニメーションの表示.md)

<div class="impl-ref">

**実装参照**：`sepika_design_jp::run_member_design_checks`、`sepika_design_jp::run_member_design_checks_from_saved_response`、`crates/sepika-design-jp/src/member_design_check.rs`、`crates/sepika-design-jp/src/design_position.rs`。

</div>
