use sepika_core::ids::ElemId;
use sepika_design_jp::{CheckKind, CheckOutcome};

/// 軸力・曲げ・せん断の成立条件を単独で調べる。独立の曲げ付着だけで決まる行を区別する。
pub fn strength_rows(rows: &mut Vec<(ElemId, f64, CheckOutcome)>) {
    rows.retain_mut(|(_, _, outcome)| match outcome {
        CheckOutcome::Checked(result) => {
            assert!(!result.components.is_empty());
            result
                .components
                .retain(|c| c.kind != CheckKind::FlexuralBond);
            !result.components.is_empty()
        }
        CheckOutcome::Skipped { reason } => !matches!(
            reason.as_str(),
            "円形柱は引張側主筋の周長を特定できないため曲げ付着を別途照査してください"
                | "柱の曲げ付着は普通コンクリートのFc 18〜60 N/mm²が適用範囲です"
        ),
    })
}
