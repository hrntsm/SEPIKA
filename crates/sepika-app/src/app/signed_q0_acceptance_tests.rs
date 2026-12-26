use super::*;
use crate::app::rc_beam_asymmetric_tests::input as asymmetric;
#[path = "../../../sepika-design-jp/tests/fixtures/signed_beam_gravity_model.rs"]
pub(crate) mod fixture;

#[path = "../../../sepika-design-jp/tests/fixtures/rc_beam_qd1_model.rs"]
#[allow(dead_code)]
mod rc_beam_qd1_model;

fn app() -> App {
    let mut app = App::default();
    app.load_model(fixture::model());
    app.core.analysis_cfg.rc_damage_control = false;
    app.core.analysis_cfg.qd_method = sepika_design_jp::QdMethod::Qd1;
    app.core.analysis_cfg.threads = 1;
    app
}

fn shear_demand(app: &App) -> f64 {
    let check = app.current_design_results().expect("現役検定");
    let component = check
        .member_checks
        .iter()
        .flat_map(|m| &m.positions)
        .filter_map(|p| match &p.outcome {
            sepika_design_jp::CheckOutcome::Checked(c) => Some(c),
            _ => None,
        })
        .flat_map(|c| &c.components)
        .find(|c| c.kind == sepika_design_jp::CheckKind::Shear)
        .unwrap_or_else(|| panic!("せん断検定: {:?}", check.member_checks));
    let section = component.section.as_ref().unwrap();
    let sepika_design_jp::SectionComparison::RcShear {
        demand_n,
        allowable_n,
        method,
        ..
    } = &section.comparison
    else {
        panic!("RC梁せん断の採用値がありません")
    };
    if !app.core.analysis_cfg.rc_damage_control {
        assert_eq!(method[0], Some(sepika_design_jp::QdMethod::Qd1));
    }
    let demand = demand_n[0].unwrap();
    assert!((component.ratio * allowable_n[0].unwrap() - demand).abs() < 1e-6);
    demand
}

#[test]
fn signed_q0_gui_selected_combination_observes_independent_end_reactions() {
    let mut app = app();
    let dead = app.core.model.load_cases[0].id;
    app.core.model.combinations[0]
        .terms
        .splice(0..1, [(dead, f64::MAX), (dead, 1.0), (dead, -f64::MAX)]);
    // 片側3本の直径22 mmの主筋と有効せい539 mmから求めた両端降伏時のせん断力。
    let mechanism_n = 63_618.820_460_723_78;
    for merged in [false, true] {
        if merged {
            let live = app.core.model.load_cases[1].member.pop().unwrap();
            app.core.model.load_cases[0].member.push(live);
        }
        app.run_combination(0);
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
        let result = app.current_design_results().unwrap();
        assert_eq!(
            result.design_load_terms(&app.core.model, result.detail_index),
            [(dead, 1.0), (LoadCaseId(1), 1.0), (LoadCaseId(2), 1.0)]
        );
        assert_eq!(result.statics.len(), 3);
        let csv = crate::summary::build_report_csv(&app);
        assert_eq!(csv.matches("0,\"任意名称\",Dead,1\n").count(), 1);
        for &(id, _) in &result.design_load_terms(&app.core.model, result.detail_index) {
            assert_eq!(app.design_case_response(id).unwrap().member_forces.len(), 1);
        }
        assert!((shear_demand(&app) - (1000.0 + mechanism_n)).abs() < 1e-6);
    }
}

#[test]
fn signed_q0_gui_nonstandard_live_factor_remains_reasoned_unchecked() {
    let mut app = app();
    app.core.model.combinations[0].terms[1].1 = 0.5;
    app.run_combination(0);
    let checks = &app.current_design_results().unwrap().member_checks;
    assert!(!checks.is_empty());
    assert!(checks.iter().flat_map(|m| &m.positions).all(|p| matches!(&p.outcome,sepika_design_jp::CheckOutcome::Skipped {reason} if reason.contains("係数"))));
}

#[test]
fn signed_q0_gui_invalid_direction_repaired_invalid_never_revives_saved_success() {
    let mut app = app();
    app.run_combination(0);
    assert!(app.core.scoped.last_error.is_none());
    assert!(shear_demand(&app) > 1000.0);
    assert!(crate::summary::build_report_csv(&app).contains(",OK,"));
    for valid in [false, true, false] {
        app.core.model.load_cases[0].member[0].dir =
            if valid { [0.0, 0.0, -1.0] } else { [0.0; 3] };
        app.core.scoped.staleness.mark_edited();
        assert!(app.require_selected_static_input().is_err());
        assert!(app.current_design_results().is_none());
        assert!(!crate::summary::build_report_csv(&app).contains(",OK,"));
        let before = rmp_serde::to_vec_named(&app.core.model).unwrap();
        app.run_combination(0);
        if valid {
            assert!(app.core.scoped.last_error.is_none());
            assert!(shear_demand(&app) > 1000.0);
        } else {
            let reason = app.core.scoped.last_error.as_deref().unwrap();
            for token in ["荷重ケース 0", "任意名称", "member[0]", "部材 0", "正規化"]
            {
                assert!(reason.contains(token), "{reason}");
            }
            assert_eq!(rmp_serde::to_vec_named(&app.core.model).unwrap(), before);
            assert!(app.require_selected_static_input().is_err());
            assert!(app.current_static().is_none());
            assert!(app.current_design_results().is_none());
            assert!(!crate::summary::build_report_csv(&app).contains(",OK,"));
        }
    }
}

#[test]
fn damage_control_rebuilds_the_combination_from_saved_cases() {
    let mut app = app();
    app.core.model.nodes[1]
        .restraint
        .set_free(sepika_core::dof::Dof::Uz);
    app.core.analysis_cfg.rc_damage_control = true;
    app.core.model.combinations.truncate(1);
    app.run_combination(0);
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    // 左端の支点反力は固定・積載の部材荷重各1 kNと先端の地震荷重10 kNの和。
    assert!((shear_demand(&app) - 12_000.0).abs() < 0.1);

    let bundle = app.core.scoped.results.as_mut().unwrap();
    bundle.combos[0].1.clear();
    app.run_design_check();
    assert!((shear_demand(&app) - 12_000.0).abs() < 1e-6);

    app.run_linear_static(LoadCaseId(2));
    app.run_design_check();
    let results = app.current_design_results().unwrap();
    let positions = &results.member_checks[0].positions;
    assert!(!positions.is_empty());
    assert!(positions.iter().all(|position| {
        matches!(&position.outcome, sepika_design_jp::CheckOutcome::Skipped { reason } if reason.contains("G+P"))
    }));
}

fn rc_qd1_model() -> sepika_core::model::Model {
    use sepika_core::dof::Dof6Mask;
    use sepika_core::ids::ElemId;
    use sepika_core::model::MemberLoad;

    let mut model = fixture::model();
    model.nodes[1].coord[0] = 4000.0;
    model.nodes[1].restraint = Dof6Mask::FIXED;
    model.load_cases[0].member = vec![MemberLoad::full_length_uniform(
        ElemId(0),
        [0.0, 0.0, -1.0],
        4000.0,
        10.0,
    )];
    model.load_cases[1].member.clear();
    model
}

#[test]
fn qd1_does_not_use_simple_span_q0_at_a_rotation_only_end_of_a_loaded_beam() {
    use sepika_core::dof::Dof;
    use sepika_design_jp::{CheckKind, CheckOutcome, QdMethod};
    use sepika_solver::statics::linear::linear_static_once;

    let mut app = app();
    for (supported, end_reactions_n) in [(true, [20_000.0, 20_000.0]), (false, [40_000.0, 0.0])] {
        let mut model = rc_qd1_model();
        model.nodes[1].restraint.set(Dof::Uz, supported);
        let solved = linear_static_once(&model, model.load_cases[0].id).unwrap();
        let forces = &solved.member_forces[0].1.at;
        let [(i, i_force), (j, j_force)] = [forces[0], *forces.last().unwrap()];
        assert_eq!([i, j], [0.0, 1.0]);
        for (actual_n, expected_n) in [i_force[1], -j_force[1]].into_iter().zip(end_reactions_n) {
            assert!(
                (actual_n - expected_n).abs() < 1e-6,
                "{actual_n} != {expected_n}"
            );
        }
        assert_eq!(
            sepika_job::design_q0::rc_beam_q0_for_gravity_cases(&model, &model.elements[0]),
            Ok(Some(20_000.0))
        );

        app.core.analysis_cfg.qd_method = QdMethod::Qd1;
        assert!(app.load_model(model));
        app.run_combination(0);
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
        if supported {
            assert!(shear_demand(&app) > 20_000.0);
        } else {
            let positions = &app.current_design_results().unwrap().member_checks[0].positions;
            for xi in [0.0, 0.5, 1.0] {
                assert!(positions.iter().any(|position| position.xi == xi && matches!(&position.outcome,
                    CheckOutcome::Skipped { reason } if reason.contains("j端") && reason.contains("局所Qy方向の反力")
                )), "{positions:?}");
            }
            assert!(positions.iter().all(|position| match &position.outcome {
                CheckOutcome::Skipped { .. } => true,
                CheckOutcome::Checked(result) => result
                    .components
                    .iter()
                    .all(|component| component.kind != CheckKind::Shear),
            }));
        }
    }
}

#[test]
fn slab_qd1_inputs_and_checked_warning_round_trip_in_ovika_without_changing_analysis_identity() {
    use sepika_core::ids::ElemId;
    use sepika_design_jp::{CheckKind, CheckOutcome, LoadTerm, MemberDesignCheckOptions, QdMethod};
    use sepika_element::frame::beam::MemberForces;
    use sepika_io::ovika::{load_ovika, save_ovika, OvikaExtras};

    let mut model = rc_beam_qd1_model::beam_with_recorded_continuous_slab_rebar();
    let original_analysis_identity = model.calculation_model();
    let slab = model
        .slabs
        .iter_mut()
        .find(|slab| {
            slab.plate
                .top_reinforcement
                .as_ref()
                .is_some_and(|layout| !layout.straight_bars.is_empty())
        })
        .unwrap();
    slab.plate.top_reinforcement.as_mut().unwrap().straight_bars[0].ends_mm[1][0] = 6501.0;
    assert!(original_analysis_identity.eq_ignoring_dofmap(&model.calculation_model()));

    let response = [(
        ElemId(0),
        MemberForces {
            at: vec![(0.5, [0.0, 60_000.0, 0.0, 0.0, 0.0, 10e6])],
        },
    )];
    let gravity = [(
        ElemId(0),
        MemberForces {
            at: vec![(0.5, [0.0, -10_000.0, 0.0, 0.0, 0.0, 0.0])],
        },
    )];
    let q0_by_elem = std::collections::HashMap::from([(ElemId(0), 0.0)]);
    let options = MemberDesignCheckOptions {
        term: LoadTerm::Short,
        qd_method: QdMethod::Qd1,
        long_member_forces: Some(&gravity),
        q_simple_by_elem: Some(&q0_by_elem),
        ..Default::default()
    };
    let report =
        sepika_design_jp::run_member_design_checks(&model, &response, &[], &options).unwrap();
    assert!(report.diagnostics.iter().any(|d| d.code == "D07020"
        && d.target == Some(sepika_core::diagnostic::DiagTarget::Member(ElemId(0)))
        && d.position.as_deref() == Some("ξ=0.5")));
    assert!(!report
        .diagnostics
        .iter()
        .any(|d| matches!(d.code.as_str(), "D07034" | "D07035")));
    let checks = report.member_checks;
    let path = std::env::temp_dir().join(format!("sepika-qd1-slab-{}.ovika", uuid::Uuid::new_v4()));
    let results = rmp_serde::to_vec_named(&checks).unwrap();
    save_ovika(
        &path,
        &model,
        OvikaExtras {
            results: Some(&results),
            ..Default::default()
        },
    )
    .unwrap();
    let restored = load_ovika(&path);
    std::fs::remove_file(path).unwrap();
    let restored = restored.unwrap();
    assert_eq!(model.slabs, restored.model.slabs);
    let restored_checks: Vec<(ElemId, f64, CheckOutcome)> =
        rmp_serde::from_slice(&restored.results.unwrap()).unwrap();
    assert_eq!(checks, restored_checks);
    let shear = restored_checks
        .iter()
        .filter(|(id, xi, _)| *id == ElemId(0) && *xi == 0.5)
        .find_map(|(_, _, outcome)| match outcome {
            CheckOutcome::Skipped { .. } => None,
            CheckOutcome::Checked(result) => result
                .components
                .iter()
                .find(|c| c.kind == CheckKind::Shear),
        })
        .unwrap_or_else(|| panic!("{restored_checks:?}"));
    assert!(shear.ratio > 0.0 && shear.ratio <= 1.0);
    assert!(shear
        .rc_beam_qd1_slab_warning()
        .unwrap()
        .contains("過小評価"));
}

fn eccentric_beam_frame() -> sepika_core::model::Model {
    use sepika_core::ids::StoryId;
    use sepika_core::model::Story;
    let mut model = rc_beam_qd1_model::model();
    rc_beam_qd1_model::add_columns_at_outer_nodes(&mut model, [0.0, 1.0, 0.0]);
    model.elements[0].end_offsets_mm = [[0.0, 0.0, 1000.0], [0.0, 0.0, -500.0]];
    model.elements[2].local_axis.ref_vector = [1.0, 1.0, 0.0];
    // 45度回転柱は梁が両軸に等しく投影される。柱頭剛域を両方向とも明示し、梁のフェイス位置は自動で求める。
    model.elements[2].rigid_zone.source_j = sepika_core::model::ZoneSource::Manual;
    model.elements[2].rigid_zone.length_j = 675.0;
    model.elements[2].rigid_zone.local_z_mm = Some([0.0, 675.0]);
    model.sections[1].rebar_material = model.sections[0].rebar_material;
    model.sections[1].shear_rebar_material = model.sections[0].shear_rebar_material;
    for node in &mut model.nodes {
        node.coord[2] += 3000.0;
    }
    model.stories = vec![
        Story::new(StoryId(0), "1F".into(), Some(0.0), Some(0.0)),
        Story::new(StoryId(1), "2F".into(), Some(3000.0), Some(0.0)),
    ];
    for story in &mut model.stories {
        story.weight_override = Some(100_000.0);
    }
    let source = fixture::model();
    model.load_cases = source.load_cases;
    model.combinations = source.combinations;
    model
}

#[test]
fn inclined_beam_without_a_single_rc_column_end_face_stops_preparation() {
    let mut app = App::default();
    assert!(app.load_model(eccentric_beam_frame()));
    app.run_preparation();
    let error = app.core.scoped.last_error.as_deref().unwrap();
    assert!(
        error.contains("RC柱の内法高さ") && error.contains("大梁 ID 0 の材軸が柱軸に直交しない"),
        "{error}"
    );
    assert!(app.current_static().is_none());
}

#[test]
fn eccentric_beam_static_check_uses_saved_rotated_column_face_for_both_response_and_ql() {
    use sepika_core::ids::{ElemId, MaterialId, SectionId};
    use sepika_core::model::{FrameSectionUse, MaterialCategory};
    use sepika_core::section_shape::SectionShape;
    use sepika_design_jp::{CheckKind, CheckOutcome, QdMethod};
    let mut model = eccentric_beam_frame();
    // 傾斜梁ではRC柱の内法を確定できないため、同じ外形の角形鋼管柱で梁の実柱面を検証する。
    let mut steel = asymmetric::material("SN400B", MaterialCategory::Steel);
    steel.id = MaterialId(model.materials.len() as u32);
    let mut column = SectionShape::SteelBox {
        height: 500.0,
        width: 500.0,
        thick: 20.0,
        horizontal_thick: 20.0,
        corner_r: Some(0.0),
    }
    .to_section(SectionId(1), "C1".into());
    column.frame_use = Some(FrameSectionUse::Column);
    column.material = Some(steel.id);
    model.materials.push(steel);
    model.sections[1] = column;
    let xi = 1.0 - 250.0 * std::f64::consts::SQRT_2 / 4500.0;
    let length_mm = f64::hypot(4500.0, 1500.0);
    let span_mm = xi * length_mm;
    let load_n = 500_000.0;
    for j_load_mm in [4000.0, 4500.0] {
        let mut model = model.clone();
        model.load_cases[0].member = vec![fixture::point(1500.0, load_n)];
        model.load_cases[1].member = vec![fixture::point(j_load_mm, load_n)];
        let mut app = App::default();
        assert!(app.load_model(model));
        app.core.analysis_cfg.rc_damage_control = false;
        app.core.analysis_cfg.qd_method = QdMethod::Qd1;
        app.run_preparation();
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
        app.run_combination(0);
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
        let result = app.current_static().unwrap();
        let (_, member) = result
            .member_forces
            .iter()
            .find(|(id, _)| *id == ElemId(0))
            .unwrap();
        let (_, faces) = result
            .girder_column_face_forces
            .iter()
            .find(|(id, _)| *id == ElemId(0))
            .unwrap();
        assert!(faces[0].is_err());
        let j = faces[1].as_ref().unwrap();
        assert!((j.face.position_mm - span_mm).abs() < 1e-8);
        assert!(member.at.iter().all(|(pos, _)| (pos - xi).abs() > 1e-6));
        let checked = app.current_design_results().unwrap();
        let check = checked
            .member_checks
            .iter()
            .find(|m| m.elem == ElemId(0))
            .unwrap();
        let rows = check.positions.iter().filter(|p| (p.xi - xi).abs() < 1e-12);
        assert!(
            rows.clone().any(|row| matches!(&row.outcome,
            CheckOutcome::Skipped { reason } if reason.contains("傾斜梁の主筋"))),
            "{:?}",
            check.positions
        );
        if j_load_mm < span_mm {
            let shear = rows
                .clone()
                .find_map(|row| match &row.outcome {
                    CheckOutcome::Checked(result) => result
                        .components
                        .iter()
                        .find(|c| c.kind == CheckKind::Shear),
                    CheckOutcome::Skipped { .. } => None,
                })
                .unwrap_or_else(|| panic!("{:?}", check.positions));
            assert!(shear.ratio > 1.0, "{shear:?}");
            let q0_n = (load_n * 4500.0 / length_mm) * (1500.0 + j_load_mm) / span_mm;
            let demand_n = q0_n + 293_562_225.0 / span_mm;
            assert!(
                shear.detail.contains(&format!("QD={demand_n:.1} N")),
                "{shear:?}"
            );
            assert!(
                shear.detail.contains(&format!("Q0={q0_n:.1} N")),
                "{shear:?}"
            );
        } else {
            assert!(
                rows.clone().any(
                    |row| matches!(&row.outcome, CheckOutcome::Skipped { reason }
                if reason.contains("内法外の部材荷重から内法への伝達を確認できません"))
                ),
                "{:?}",
                check.positions
            );
        }
    }
}

#[test]
fn individual_and_batch_checks_trace_cases_and_reject_missing_sources() {
    for batch in [false, true] {
        let mut app = app();
        app.core.model.combinations[0].terms[2].1 = -1.0;
        let mut extra = app.core.model.load_cases[0].clone();
        extra.id = LoadCaseId(3);
        app.core.model.load_cases.push(extra);
        if batch {
            app.run_static_all();
            app.select_displayed_result(StaticKey::Combo(0));
            app.run_design_check();
        } else {
            app.run_combination(0);
        }
        let bundle = app.current_design_results().unwrap();
        assert_eq!(
            bundle
                .statics
                .iter()
                .any(|(key, _)| *key == StaticCaseKey::User(LoadCaseId(3))),
            batch
        );
        if !batch {
            assert_eq!(bundle.statics.len(), 3);
        }
        assert_eq!(
            bundle.design_load_terms(&app.core.model, bundle.detail_index),
            [
                (LoadCaseId(0), 1.0),
                (LoadCaseId(1), 1.0),
                (LoadCaseId(2), -1.0)
            ]
        );
        let (mut reopened, path) = super::result_contract_tests::restore(
            &app,
            bundle.analysis_contract_version,
            bundle.design_contract_version,
            &format!("traced-combo-{batch}"),
        );
        std::fs::remove_file(path).unwrap();
        let saved = reopened.current_design_results().unwrap();
        assert_eq!(
            saved.design_load_terms(&reopened.core.model, saved.detail_index),
            bundle.design_load_terms(&app.core.model, bundle.detail_index)
        );
        assert_eq!(shear_demand(&reopened), shear_demand(&app));
        reopened.run_design_check();
        assert_eq!(shear_demand(&reopened), shear_demand(&app));
        reopened.core.scoped.results.as_mut().unwrap().combos[0]
            .1
            .terms[2]
            .1 = 1.0;
        assert!(reopened.current_design_results().is_none());
        let stored = reopened.core.scoped.results.as_mut().unwrap();
        stored.combos[0].1.terms[2].1 = -1.0;
        stored
            .statics_mut()
            .retain(|(key, _)| *key != StaticCaseKey::User(LoadCaseId(2)));
        assert!(reopened.current_design_results().is_none());
        assert!(reopened.require_selected_static_input().is_err());
        reopened.run_design_check();
        if batch {
            let saved = reopened.current_design_results().unwrap();
            assert!(matches!(&saved.design_rows[0].status,
                CheckStatus::Failed(reason) if reason.contains("荷重ケース 2")));
            assert_eq!(saved.detail_index, Some(1));
            assert_eq!(
                saved.design_load_terms(&reopened.core.model, saved.detail_index),
                [(LoadCaseId(0), 1.0), (LoadCaseId(1), 1.0)]
            );
            let all = saved.envelope(CheckScope::All, sepika_design_jp::CheckRatioFilter::Max);
            assert_eq!(all.failed, 1);
            assert!(all.overall.incomplete);
            reopened
                .core
                .scoped
                .results
                .as_mut()
                .unwrap()
                .statics_mut()
                .clear();
            reopened.run_all_design_checks();
            let saved = reopened.current_design_results().unwrap();
            assert!(saved.detail_index.is_none());
            assert_eq!(saved.design_rows.len(), 2);
            assert!(saved.design_rows.iter().all(|row| matches!(
                &row.status, CheckStatus::Failed(reason) if reason.contains("荷重ケース 0")
            )));
            assert_eq!(
                saved
                    .envelope(CheckScope::All, sepika_design_jp::CheckRatioFilter::Max)
                    .overall
                    .verdict(),
                "未検定"
            );
            continue;
        }
        assert!(reopened.current_design_results().is_none());
        assert!(reopened
            .core
            .scoped
            .last_error
            .as_deref()
            .unwrap()
            .contains("荷重ケース 2"));
    }
}

#[test]
fn slab_beam_seismic_end_uses_rectangular_section_without_steel_girders() {
    use sepika_core::dof::{Dof, Dof6Mask};
    use sepika_core::ids::ElemId;
    use sepika_core::ids::{LoadCaseId, MaterialId, StoryId};
    use sepika_core::model::{LoadCaseKind, MemberLoad, MemberLoadKind, Story};
    use sepika_design_jp::{CheckKind, CheckOutcome, CheckRatioFilter};
    let mut model = rc_beam_qd1_model::beam_with_recorded_continuous_slab_rebar();
    model.sections[0] = asymmetric::section(350.0, 600.0, 25.0, &[4, 4], &[4, 4]);
    model.sections[1].rebar_material = Some(MaterialId(1));
    model.sections[1].shear_rebar_material = Some(MaterialId(1));
    model.stories = vec![
        Story::new(StoryId(0), "基礎".into(), Some(-3000.0), Some(0.0)),
        Story::new(StoryId(1), "2F".into(), Some(300.0), Some(-300.0)),
    ];
    for slab in &mut model.slabs {
        slab.reference_story = Some(StoryId(1));
    }
    for node in &mut model.nodes {
        node.restraint = Dof6Mask::FIXED;
        node.story = Some(StoryId(u32::from(node.coord[2] >= 0.0)));
    }
    model.nodes.last_mut().unwrap().restraint.set_free(Dof::Ux);
    model.load_cases[0].nodal.clear();
    model.load_cases[0].member.push(MemberLoad::manual(
        ElemId(0),
        [0.0, 0.0, 1.0],
        MemberLoadKind::Distributed {
            a: 0.0,
            b: 6500.0,
            w1: 200.0,
            w2: 200.0,
        },
    ));

    for node in &mut model.nodes {
        if node.coord[2] >= 0. {
            for d in [Dof::Ux, Dof::Uy, Dof::Rz] {
                node.restraint.set_free(d);
            }
        }
    }
    let mut eq = model.load_cases[1].clone();
    eq.id = LoadCaseId(2);
    eq.name = "検証用地震".into();

    eq.nodal.push(sepika_core::model::NodalLoad::manual(
        model.nodes[0].id,
        [1000., 0., 0., 0., 0., 0.],
    ));
    model.load_cases.push(eq);
    model.combinations[0].name = "G+P+K".into();
    model.combinations[0].terms.push((LoadCaseId(2), 1.));

    for (kind, expected, ok) in [
        (LoadCaseKind::Seismic, 1.050772, false),
        (LoadCaseKind::Wind, 0.867384, true),
    ] {
        model.load_cases[2].kind = kind;
        for all in [false, true] {
            let mut app = App::default();
            assert!(app.load_model(model.clone()));
            app.core.analysis_cfg.rc_damage_control = true;
            if all {
                app.run_static_all();
            } else {
                app.run_combination(0);
            }
            let check = |app: &App| {
                let results = app.current_design_results().unwrap();
                let env =
                    results.envelope(CheckScope::All, CheckRatioFilter::Kind(CheckKind::Bending));
                let end = env.positions[&ElemId(0)].first_key_value().unwrap().1;
                let (ratio, verdict) = end.displayed().unwrap();
                let zone = app.core.model.elements[0].rigid_zone;
                assert_eq!(zone.bending_arms_mm(), [[100.0, 100.0], [87.5, 87.5]]);
                assert!(
                    (ratio - expected).abs() < 1e-5,
                    "{kind:?} {ratio} {:?}",
                    end.governing.unwrap().component
                );
                assert_eq!(verdict, ok);
                let adopted = end.governing.unwrap();
                assert!(matches!(adopted.outcome, CheckOutcome::Checked(_)));
                assert!(adopted.component.detail.contains(if ok {
                    "T形断面"
                } else {
                    "梁本体の矩形断面"
                }));
            };
            check(&app);
            app.run_design_check();
            check(&app);
        }
    }
}
