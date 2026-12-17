# 荷重継続時間と検定範囲

[許容応力度・部材検定](../index.md)の項目一覧

保存組合せの係数と荷重ケース種別から長期・短期を判定します。名称は許容値を決めません。
常時G+Pと多雪0.7Sは長期、Sと風・地震の組合せは短期です。
任意係数・その他の荷重種別・地震重量用積載の混用など一意に判定できない条件は理由付き未検定です。
荷重ケース単体は種別により継続時間を表示し、直前の選択状態を引き継ぎません。
単独の雪・風・地震表示では主架構の組合せ検定は未実施です。G+Pを含む保存組合せを選択してください。
小梁・床の表のうち小梁・床板は長期略算として表示し、選択した短期等の検定済みを意味しません。独立鋼間柱は専用入力で指定した保存組合せと期間に対して検定します。

法令組合せ、部材内力の単位、積載用途別入力、多雪・風の適用条件と未確認原典は[荷重組合せ](../../../theory/loads/04_荷重組合せ.md)を参照してください。

<div class="impl-ref">

**実装参照**：`sepika_design_jp::design_load::{combination_design_state, case_design_state}`、`crates/sepika-design-jp/src/design_load/combination.rs`、`sepika_job::member_design::check_frames`（`crates/sepika-job/src/member_design.rs`）。

</div>
