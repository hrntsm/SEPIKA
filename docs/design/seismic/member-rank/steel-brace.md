# 筋かいの種別

[部材の分類（FA〜FD・WA〜WD・BA〜BC）](../03_部材ランク.md)の項目一覧

筋かいの種別判定に用いるFも、通常鋼部材と同じ[材種・実板厚の選択規則](../../allowable/01_03_鋼材の許容応力度.md#鋼材のf値と入力条件)に従います。既知材種の表のFを保存された降伏応力で上書きせず、材料・必要厚・直接入力強度の不備を既定値で補いません。

| | 有効細長比 \\( \lambda \\) | 筋かいの種別 |
|---|---|---|
| (一) | \\( \lambda \le 495/\sqrt{F} \\) | BA |
| (二) | \\( 495/\sqrt{F} < \lambda \le 890/\sqrt{F} \\) 又は \\( 1980/\sqrt{F} \le \lambda \\) | BB |
| (三) | \\( 890/\sqrt{F} < \lambda < 1980/\sqrt{F} \\) | BC |

<div class="impl-ref">

**実装参照**：`sepika_design_jp::secondary::width_thickness::s_member_rank_by_kihon`（`crates/sepika-design-jp/src/secondary/width_thickness/member_rank.rs`）が幅厚比限界値による柱・はりの種別（角形鋼管の鋼種別限界値を含む）を判定し、筋かいは `sepika_design_jp::secondary::ds_group::steel_brace_type` が有効細長比から判定します。

</div>
