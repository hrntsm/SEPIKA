use crate::app::App;
use sepika_core::ids::{ElemId, LoadCaseId, MaterialId, NodeId, SectionId};
use sepika_core::model::{ElementKind, Model};
use sepika_core::model::{EndCondition, FrameSectionUse, LoadCase, LoadCaseKind, LoadCombination};
use sepika_core::section_shape::SectionShape;
use sepika_design_jp::steel_route_two::{apply_steel_route_two, SeismicScope, SteelRouteTwoDemand};
use sepika_design_jp::{CheckComponent, CheckKind, CheckResult};
use sepika_design_jp::{CheckOutcome, MemberDesignCheckOptions, MemberDesignCheckReport};
use std::collections::HashMap;

include!("../../../../tests/support/steel_route_two_fixtures.rs");

#[test]
fn opting_in_reuses_the_same_signed_combination_and_saved_seismic_case() {
    use crate::app::references::ResultInputKey;
    use sepika_core::ids::StoryId;
    use sepika_core::model::NodalLoad;
    let mut model = portal_with_brace();
    model.stress_cfg.no_long_axial_brace = true;
    model.load_cases[1].name = "EX".into();
    model.load_cases[1].nodal = [NodeId(2), NodeId(3)]
        .into_iter()
        .map(|node| NodalLoad::seismic_ai(StoryId(1), node, [20_000.0, 0.0, 0.0, 0.0, 0.0, 0.0]))
        .collect();
    let name = "G+P-EX 検証";
    model.combinations.push(LoadCombination {
        id: sepika_core::ids::LoadCombinationId(0),
        display_only: false,
        name: name.into(),
        terms: vec![
            (LoadCaseId(0), 1.0),
            (LoadCaseId(2), 1.0),
            (LoadCaseId(1), -1.0),
        ],
    });
    let mut app = App::default();
    assert!(app.load_model(model));
    app.run_combination(0);
    let key = ResultInputKey::Combo(app.core.model.combinations[0].id);
    assert!(
        app.require_result_input(key.clone()).is_ok(),
        "{:?}",
        app.core.scoped.last_error
    );
    let brace_n = |app: &App| {
        app.current_static()
            .unwrap()
            .member_forces
            .iter()
            .find(|(id, _)| *id == ElemId(3))
            .unwrap()
            .1
            .at[0]
            .1[0]
    };
    assert!(brace_n(&app) < -1.0);
    let before = app.current_static().unwrap().member_forces.clone();
    app.core.analysis_cfg.steel_route_two = true;
    assert!(app.require_result_input(key).is_ok());
    app.run_design_check();
    let report = app.current_design_results().unwrap();
    assert_eq!(app.current_static().unwrap().member_forces, before);
    let ordinary_n = brace_n(&app);
    assert!(app
        .design_case_response(LoadCaseId(1))
        .unwrap()
        .seismic_forces
        .is_some());
    let bytes = rmp_serde::to_vec_named(&report.member_checks).unwrap();
    let saved: Vec<crate::app::MemberChecks> = rmp_serde::from_slice(&bytes).unwrap();
    let position = saved
        .iter()
        .find(|row| row.elem == ElemId(3))
        .unwrap()
        .positions
        .iter()
        .find(|p| p.seismic_scope.is_some())
        .unwrap();
    assert_eq!(
        position.seismic_scope.as_ref().unwrap().overview(),
        sepika_design_jp::steel_route_two::SCOPE
    );
    let CheckOutcome::Checked(checked) = &position.outcome else {
        panic!("筋かいの検定結果がありません")
    };
    let section = checked
        .components
        .iter()
        .find_map(|part| part.section.as_deref())
        .unwrap();
    assert!((section.forces[0].unwrap() - ordinary_n).abs() < 1e-5);
    assert!(section.amplified_forces.unwrap()[0].unwrap() < 0.0);
    assert!(position
        .scope_description()
        .unwrap()
        .contains("地震成分の倍率"));
    assert!(report.member_checks.iter().any(|member| {
        member.elem == ElemId(3)
            && member
                .positions
                .iter()
                .any(|p| matches!(p.seismic_scope, Some(SeismicScope::Amplified(_))))
    }));
}

#[test]
fn held_direction_reports_incomplete_and_keeps_an_independent_geometry_failure() {
    let model = crate::sample::portal_frame();
    let check = |basis: &str, kind, ratio| {
        CheckOutcome::Checked(CheckResult {
            basis: basis.into(),
            detail: String::new(),
            components: vec![CheckComponent {
                section: None,
                kind,
                ratio,
                detail: String::new(),
            }],
        })
    };
    let report = MemberDesignCheckReport {
        member_checks: vec![
            (
                ElemId(0),
                0.5,
                check("軸力曲げ", CheckKind::AxialBending, 0.8),
            ),
            (
                ElemId(1),
                0.5,
                check(
                    "円形鋼管の部材共通の径厚比（鋼構造許容応力度設計規準2019年 式(9.6)）",
                    CheckKind::Provision,
                    1.2,
                ),
            ),
        ],
        ..Default::default()
    };
    let report = apply_steel_route_two(
        report,
        &sepika_design_jp::member_design_check::PreparedMemberDesign::new(&model).unwrap(),
        &MemberDesignCheckOptions::default(),
        &[],
        Ok(SteelRouteTwoDemand {
            member_forces: Vec::new(),
            column_transfer: Vec::new(),
            stories: Vec::new(),
            factor_by_member: HashMap::new(),
            unconfirmed: HashMap::new(),
            direction_issue: Some("筋かいの圧縮,要確認".into()),
        }),
    );
    assert!(report
        .member_checks
        .iter()
        .any(|(_, row)| matches!(row.seismic_scope, Some(SeismicScope::Unavailable))));
    let mut app = App::default();
    assert!(app.load_model(model));
    app.core.scoped.results = Some(crate::app::ResultsBundle {
        unassigned: crate::app::FrameChecks {
            member_checks: crate::app::group_member_checks(report.member_checks),
            ..Default::default()
        },
        ..Default::default()
    });
    app.certify_design_fixture();
    let csv = crate::summary::build_report_csv(&app);
    assert!(csv.contains(&format!(
        "\"{}。S造ルート2 未算定（筋かいの圧縮,要確認）\"",
        sepika_design_jp::MEMBER_TORSION_CHECK_SCOPE,
    )));
    assert!(csv.contains("1.2000,NG"));
    assert!(!csv.contains("0.8000,OK"));
}
