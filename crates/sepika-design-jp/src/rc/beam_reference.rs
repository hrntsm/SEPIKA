use sepika_core::diagnostic::Diagnostic;
use sepika_core::ids::ElemId;
use sepika_element::factory::BeamReferenceRatios;
use sepika_section::rc_capacity::RC_BEAM_TEST_PT;

/// その断面の降伏モーメント・剛性低下率に適用する実験範囲を照合する。
pub fn notice(member: ElemId, section: BeamReferenceRatios) -> Option<Diagnostic> {
    let BeamReferenceRatios {
        position,
        ratios,
        span_ratio,
    } = section;
    let mut outside = vec![];
    if !RC_BEAM_TEST_PT.contains(&ratios.pt_yield_ratio) {
        outside.push(format!("My用 {:.4}%", ratios.pt_yield_ratio * 100.0));
    }
    if ratios.alpha_outside_test_range(span_ratio) {
        outside.push(format!("αy用 {:.4}%", ratios.pt_alpha_ratio * 100.0));
    }
    (!outside.is_empty()).then(|| Diagnostic::warning("D07003",format!("部材 ID {} の{}の引張鉄筋比（{}）が解説の実験資料範囲0.4～2.8%を外れます。実値で計算するため、耐力の過大評価や変形の過小評価に注意してください。",member.0,position,outside.join("、"))).member(member).at(position))
}
#[test]
fn 実験範囲の両端は含み短スパン式では剛性用の鉄筋比を比較しない() {
    let message = |pt_yield_ratio, pt_alpha_ratio, span_ratio| {
        notice(
            ElemId(17),
            BeamReferenceRatios {
                position: "i端下端引張",
                span_ratio,
                ratios: sepika_section::rc_capacity::RcRebarRatios {
                    pt_yield_ratio,
                    pt_alpha_ratio,
                    pt_shear_percent: 0.,
                },
            },
        )
    };
    assert_eq!(message(0.004, 0.028, 2.), None);
    assert_eq!(message(0.028, 0.003, 1.99), None);
    let upper = message(0.029, 0.003, 1.99).unwrap();
    assert_eq!(upper.code, "D07003");
    assert_eq!(
        upper.target,
        Some(sepika_core::diagnostic::DiagTarget::Member(ElemId(17)))
    );
    assert_eq!(upper.position.as_deref(), Some("i端下端引張"));
    assert!(upper.contains("My用 2.9000%") && !upper.contains("αy用"));
    let lower = message(0.028, 0.003, 2.).unwrap();
    assert!(
        lower.contains("i端下端引張") && lower.contains("αy用 0.3000%") && !lower.contains("My用")
    );
}
