#[path = "../../sepika-solver/tests/support/pushover_column_model.rs"]
mod column;
#[path = "../../sepika-core/tests/support/frame_members.rs"]
mod frame_members;
use sepika_core::{
    dof::Dof6Mask,
    ids::ElemId,
    model::{Model, RcBrittleMember},
};
use sepika_job::{brittle::brittle_qu, compute::compute_pushover, AnalysisSettings};
use sepika_solver::{nonlinear::pushover::PushoverResult, statics::analysis::SeismicDir};

fn input() -> Model {
    let (mut m, _, _, _) = column::rc_hinge_model();
    m.nodes[1].coord[2] = 1200.;
    m.nodes[1].restraint = Dof6Mask(0b111110);
    m.stories[1].elevation = Some(1200.);
    m.stories[1].seismic_weight = Some(4_000_000.);
    m.elements[0].rigid_zone.face_i = Some(0.);
    m.elements[0].rigid_zone.face_j = Some(0.);
    let selection = &mut m.stress_cfg.rc_brittle[0];
    selection.members.push(RcBrittleMember {
        elem: ElemId(0),
        layer: 0,
        basis: "柱の破壊形式".into(),
    });
    selection.coverage = "全柱を確認".into();
    m
}

fn solve(m: &Model, n: usize) -> PushoverResult {
    let mut r = compute_pushover(
        m.clone(),
        AnalysisSettings {
            push_dir: SeismicDir::X,
            push_steps: n,
            push_use_max_disp: false,
            push_use_drift_angle: false,
            push_apply_long_term: false,
            ..Default::default()
        },
    )
    .unwrap();
    r.identify_wall_input(vec![1]);
    r
}

#[test]
fn first_brittle_column_limit_is_independent_of_increment() {
    let mut m = input();
    m.elements[0].local_axis.ref_vector = [1., 1., 0.];
    m.nodes[1].restraint = Dof6Mask(0b111100);
    for n in [5, 40] {
        let mut r = solve(&m, n);
        let event = brittle_qu(&m, &r, SeismicDir::X)
            .unwrap()
            .unwrap_or_else(|| panic!("{:?}", r.termination));

        assert!(event.restriction.is_none(), "{event:?}");
        assert_eq!(event.members, [ElemId(0)]);
        assert_eq!(event.step as usize + 1, r.steps.len());
        assert!((event.forces_n[0].1 - 529_676.55).abs() < 2., "{event:?}");
        r.confirmed_history
            .as_mut()
            .unwrap()
            .last_mut()
            .unwrap()
            .members[0]
            .rc_column_table_shear_n = None;
        assert!(brittle_qu(&m, &r, SeismicDir::X).is_err());
    }
}

#[test]
fn single_axis_qu_needs_coverage_and_intact_history() {
    let mut m = input();
    m.stress_cfg.rc_brittle[0].coverage.clear();
    let mut run = solve(&m, 5);
    let qu = brittle_qu(&m, &run, SeismicDir::X).unwrap().unwrap();
    assert!(qu.restriction.unwrap().contains("先行破壊"));
    let upper = &mut run.rc_wall_shear.as_mut().unwrap().upper;
    let saved = upper.take().unwrap();
    assert!(brittle_qu(&m, &run, SeismicDir::X).is_err());
    run.rc_wall_shear.as_mut().unwrap().upper = Some(saved);
    assert!((qu.forces_n[0].1 - 680_778.32).abs() < 2.);
    assert!(brittle_qu(&m, &run, SeismicDir::Y).is_err());
    m.stress_cfg.rc_brittle[0].coverage = "事後の追記".into();
    assert!(brittle_qu(&m, &run, SeismicDir::X).is_err());
    m.stress_cfg.rc_brittle[0].coverage.clear();
    run.confirmed_history.as_mut().unwrap()[0].members[0].rc_ultimate_shear = None;
    assert!(brittle_qu(&m, &run, SeismicDir::X).is_err());
}

#[test]
fn 破壊前に変形制限に達したときは超過側の試行を採用しない() {
    use sepika_solver::nonlinear::pushover::PushoverTermination;
    let m = input();
    let run = compute_pushover(
        m.clone(),
        AnalysisSettings {
            push_dir: SeismicDir::X,
            push_steps: 1,
            push_use_max_disp: true,
            push_max_disp: 0.5,
            push_use_drift_angle: false,
            push_apply_long_term: false,
            ..Default::default()
        },
    )
    .unwrap();
    assert_eq!(run.termination, PushoverTermination::TargetReached);
    assert!(brittle_qu(&m, &run, SeismicDir::X).unwrap().is_none());
    assert!(run.rc_wall_shear.unwrap().upper.is_none());
}

#[test]
fn two_concurrent_columns_give_one_story_qu() {
    use sepika_core::ids::NodeId;
    let mut m = input();
    for i in 0..2 {
        let mut node = m.nodes[i].clone();
        node.id = NodeId(i as u32 + 2);
        node.coord[1] += 3000.;
        m.nodes.push(node);
    }
    m.stories[1].node_ids.push(NodeId(3));
    m.stories[1].seismic_weight = Some(8_000_000.);
    let mut elem = m.elements[0].clone();
    elem.id = ElemId(1);
    elem.nodes = smallvec::smallvec![NodeId(2), NodeId(3)];
    m.elements.push(elem);
    m.stress_cfg.rc_brittle[0].members.push(RcBrittleMember {
        elem: ElemId(1),
        layer: 0,
        basis: "同一配筋".into(),
    });
    let run = solve(&m, 10);
    let qu = brittle_qu(&m, &run, SeismicDir::X).unwrap().unwrap();
    assert_eq!(qu.members, [ElemId(0), ElemId(1)]);
    assert_eq!(qu.forces_n.len(), 1);
    assert!((qu.forces_n[0].1 - 1_361_556.64).abs() < 4.);
}

#[test]
fn negative_load_uses_its_own_selection_and_preserves_signed_shear() {
    use sepika_solver::nonlinear::pushover::PushoverSign;
    let mut m = input();
    m.stress_cfg.rc_brittle.swap(0, 1);
    let mut r = compute_pushover(
        m.clone(),
        AnalysisSettings {
            push_sign: PushoverSign::Negative,
            push_dir: SeismicDir::X,
            push_steps: 5,
            push_use_max_disp: false,
            push_use_drift_angle: false,
            push_apply_long_term: false,
            ..Default::default()
        },
    )
    .unwrap();
    r.identify_wall_input(vec![2]);
    let event = brittle_qu(&m, &r, SeismicDir::X).unwrap().unwrap();
    assert!((event.forces_n[0].1 + 680_778.32).abs() < 2.);
    let mut change = r.clone();
    change
        .confirmed_history
        .as_mut()
        .unwrap()
        .last_mut()
        .unwrap()
        .cuts[0]
        .external_n += 5000.;
    assert!(brittle_qu(&m, &change, SeismicDir::X).is_err());
}

#[test]
fn earlier_spring_limit_blocks_design_even_with_coverage() {
    use sepika_solver::nonlinear::pushover::{MemberShearYield, ShearYieldEvent};
    let m = input();
    let mut run = solve(&m, 5);
    run.shear_yields.push(ShearYieldEvent {
        step: 0,
        elem: ElemId(0),
        detail: Some(MemberShearYield {
            at_i: true,
            is_rc: true,
            shear_n: [105_000., 0.],
            limit_n: 100_000.,
            governing_axis: Some(0),
            exactly_at_limit: false,
        }),
    });
    let event = brittle_qu(&m, &run, SeismicDir::X).unwrap().unwrap();
    assert!(event.step > 0);
    assert!(event.restriction.unwrap().contains("step 0"));
}
