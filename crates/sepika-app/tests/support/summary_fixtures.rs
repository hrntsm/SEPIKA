fn incomplete_check_app(ratios: &[f64]) -> App {
    use crate::app::{JointCheck, MemberChecks, PositionCheck};
    use sepika_core::ids::{ElemId, NodeId, WallPlateId};
    use sepika_design_jp::wall_check::{WallCheck, WallCheckKind};
    use sepika_design_jp::{CheckComponent, CheckKind, CheckOutcome, CheckResult};
    let outcome = CheckOutcome::Checked(CheckResult {
        basis: "入力に対応する検定根拠".into(),
        detail: String::new(),
        components: ratios
            .iter()
            .map(|ratio| CheckComponent {
                kind: CheckKind::AxialBending,
                ratio: *ratio,
                detail: String::new(),
            })
            .collect(),
    });
    let mut app = App::default();
    assert!(app.load_model(crate::sample::portal_frame()));
    app.session_mut().core.scoped.results = Some(ResultsBundle {
        member_checks: vec![MemberChecks {
            elem: ElemId(0),
            positions: vec![PositionCheck {
                xi: 0.5,
                outcome: outcome.clone(),
            }],
        }],
        joint_checks: vec![JointCheck {
            node: NodeId(0),
            label: "接合部".into(),
            outcome: outcome.clone(),
        }],
        wall_checks: vec![WallCheck {
            plate: Some(WallPlateId(0)),
            elem: None,
            node: None,
            case: "ケース".into(),
            kind: WallCheckKind::AllowableShear,
            shear_method: None,
            seismic_target: true,
            skip_kind: None,
            outcome,
            reference_skeleton: None,
        }],
        ..Default::default()
    });
    app.session_mut().certify_design_fixture();
    assert!(app.require_design_input().is_ok());
    app
}
