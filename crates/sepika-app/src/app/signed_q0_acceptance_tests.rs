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
    let capacity: f64 = component
        .detail
        .strip_prefix("QA=")
        .unwrap()
        .split(' ')
        .next()
        .unwrap()
        .parse()
        .unwrap();
    assert!(
        component.ratio < 2.0,
        "表示QAの丸めによる需要誤差が0.1N未満になる範囲"
    );
    component.ratio * capacity
}

#[test]
fn signed_q0_gui_selected_combination_observes_independent_end_reactions() {
    let mut app = app();
    let dead = app.core.model.load_cases[0].id;
    app.core.model.combinations[0]
        .terms
        .splice(0..1, [(dead, f64::MAX), (dead, 1.0), (dead, -f64::MAX)]);
    // D22を片側3本、d=539mm。両端Muによる需要は2×0.9×at×345×d/6000。
    let mechanism_n =
        2.0 * 0.9 * (3.0 * std::f64::consts::PI * 22.0_f64.powi(2) / 4.0) * 345.0 * 539.0 / 6000.0;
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
        // 表示QAは小数第1位までなので、復元需要にもその丸め幅を認める。
        assert!((shear_demand(&app) - (1000.0 + mechanism_n)).abs() < 0.1);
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
    assert!(crate::summary::build_report_csv(&app).contains(",算定比≤1"));
    for valid in [false, true, false] {
        app.core.model.load_cases[0].member[0].dir =
            if valid { [0.0, 0.0, -1.0] } else { [0.0; 3] };
        app.core.scoped.staleness.mark_edited();
        assert!(app.require_selected_static_input().is_err());
        assert!(app.current_design_results().is_none());
        assert!(!crate::summary::build_report_csv(&app).contains(",算定比≤1"));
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
            assert!(!crate::summary::build_report_csv(&app).contains(",算定比≤1"));
        }
    }
}

#[test]
fn damage_control_uses_the_saved_seismic_combination_without_a_separate_gravity_result() {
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

    app.core.scoped.results.as_mut().unwrap().member_forces[0]
        .1
        .at[0]
        .1[1] = 0.0;
    app.run_design_check();
    let positions = &app.current_design_results().unwrap().member_checks[0].positions;
    assert!(!positions.is_empty());
    assert!(positions.iter().all(|position| {
        matches!(&position.outcome, sepika_design_jp::CheckOutcome::Skipped { reason } if reason.contains("保存応答が一致しません"))
    }));

    app.run_linear_static(LoadCaseId(2));
    app.run_design_check();
    let results = app.current_design_results().unwrap();
    let positions = &results.member_checks[0].positions;
    assert!(!positions.is_empty());
    assert!(positions.iter().all(|position| {
        matches!(&position.outcome, sepika_design_jp::CheckOutcome::Skipped { reason } if reason.contains("G+P"))
    }));
}

pub(crate) fn grouped_rc_qd1_model(split: bool) -> sepika_core::model::Model {
    use sepika_core::dof::Dof6Mask;
    use sepika_core::ids::{ElemId, NodeId};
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
    if split {
        let mut middle = model.nodes[0].clone();
        middle.id = NodeId(2);
        middle.coord[0] = 2000.0;
        middle.restraint = Dof6Mask::FREE;
        model.nodes.push(middle);
        let mut right = model.elements[0].clone();
        right.id = ElemId(1);
        right.nodes[0] = NodeId(2);
        model.elements[0].nodes[1] = NodeId(2);
        model.elements.push(right);
        model.girder_groups = vec![vec![ElemId(0), ElemId(1)]];
        model.load_cases[0].member = [ElemId(0), ElemId(1)]
            .map(|id| MemberLoad::full_length_uniform(id, [0.0, 0.0, -1.0], 2000.0, 10.0))
            .into();
    }
    model
}

#[test]
fn qd1_does_not_use_simple_span_q0_at_a_rotation_only_end_of_a_loaded_beam() {
    use sepika_core::dof::Dof;
    use sepika_design_jp::{CheckOutcome, QdMethod};
    use sepika_solver::statics::linear::linear_static_once;

    let mut app = app();
    for (supported, end_reactions_n) in [(true, [20_000.0, 20_000.0]), (false, [40_000.0, 0.0])] {
        let mut model = grouped_rc_qd1_model(false);
        model.nodes[1].restraint.set(Dof::Uz, supported);
        let solved = linear_static_once(&model, model.load_cases[0].id).unwrap();
        let forces = &solved.member_forces[0].1.at;
        let [(i, i_force), (j, j_force)] = [forces[0], *forces.last().unwrap()];
        assert_eq!([i, j], [0.0, 1.0]);
        // 上向きを正とし、節点内力と端断面力の符号をそろえる。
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
            assert!(!positions.is_empty());
            assert!(positions.iter().all(|position| matches!(&position.outcome,
                CheckOutcome::Skipped { reason } if reason.contains("j端") && reason.contains("局所Qy方向の反力")
            )), "{positions:?}");
        }
    }
}

#[test]
fn grouped_rc_qd1_static_selected_combination_preserves_whole_span_demand() {
    let mut app = app();
    let my_nmm = 0.9 * (3.0 * std::f64::consts::PI * 22.0_f64.powi(2) / 4.0) * 345.0 * 539.0;
    let expected_n = 20_000.0 + 2.0 * my_nmm / 4000.0;
    for split in [false, true] {
        assert!(app.load_model(grouped_rc_qd1_model(split)));
        app.run_combination(0);
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
        let results = app.current_design_results().unwrap();
        assert_eq!(results.member_checks.len(), if split { 2 } else { 1 });
        for member in &results.member_checks {
            let shear_components: Vec<_> = member
                .positions
                .iter()
                .filter_map(|pos| match &pos.outcome {
                    sepika_design_jp::CheckOutcome::Checked(result) => Some(&result.components),
                    _ => None,
                })
                .flatten()
                .filter(|c| c.kind == sepika_design_jp::CheckKind::Shear)
                .collect();
            assert!(!shear_components.is_empty(), "{:?}", member.positions);
            for shear in shear_components {
                let qa_n = shear
                    .detail
                    .strip_prefix("QA=")
                    .unwrap()
                    .split_whitespace()
                    .next()
                    .unwrap()
                    .parse::<f64>()
                    .unwrap();
                assert!((qa_n * shear.ratio - expected_n).abs() < 0.1, "{shear:?}");
            }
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
    let checks = sepika_design_jp::run_member_design_checks(&model, &response, &[], &options)
        .unwrap()
        .member_checks;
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
    let CheckOutcome::Checked(checked) = &restored_checks[0].2 else {
        panic!("{restored_checks:?}");
    };
    let shear = checked
        .components
        .iter()
        .find(|c| c.kind == CheckKind::Shear)
        .unwrap();
    assert!(shear.ratio > 0.0 && shear.ratio <= 1.0);
    assert!(shear
        .rc_beam_qd1_slab_warning()
        .unwrap()
        .contains("過小評価"));
}

#[test]
fn eccentric_beam_static_check_uses_saved_rotated_column_face_for_both_response_and_ql() {
    use sepika_core::ids::{ElemId, StoryId};
    use sepika_core::model::Story;
    use sepika_design_jp::{CheckKind, CheckOutcome, QdMethod};
    let mut model = rc_beam_qd1_model::model();
    rc_beam_qd1_model::add_columns_at_outer_nodes(&mut model, [0.0, 1.0, 0.0]);
    model.elements[0].end_offsets_mm = [[0.0, 0.0, 1000.0], [0.0, 0.0, -500.0]];
    model.elements[2].local_axis.ref_vector = [1.0, 1.0, 0.0];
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
    let xi = 1.0 - 250.0 * std::f64::consts::SQRT_2 / 4500.0;
    let length_mm = f64::hypot(4500.0, 1500.0);
    assert!((j.face.position_mm - xi * length_mm).abs() < 1e-8);
    assert!(member.at.iter().all(|(pos, _)| (pos - xi).abs() > 1e-6));
    let checked = app.current_design_results().unwrap();
    let check = checked
        .member_checks
        .iter()
        .find(|m| m.elem == ElemId(0))
        .unwrap();
    let row = check
        .positions
        .iter()
        .find(|p| (p.xi - xi).abs() < 1e-12)
        .unwrap();
    let CheckOutcome::Checked(checked) = &row.outcome else {
        panic!("{:?}", check.positions);
    };
    let demand_n = 1200.0 + 293_562_225.0 / (xi * length_mm);
    let shear = checked
        .components
        .iter()
        .find(|c| c.kind == CheckKind::Shear)
        .unwrap();
    assert!(
        shear.detail.contains(&format!("QD={demand_n:.1} N")),
        "{shear:?}"
    );
    assert!(checked
        .components
        .iter()
        .any(|c| c.kind == CheckKind::Bending
            && c.detail
                .contains(&format!("|mz|={:.1}", j.forces.as_ref().unwrap()[5].abs()))));
}
