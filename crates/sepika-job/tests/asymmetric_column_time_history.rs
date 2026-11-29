use sepika_core::dof::{Dof, Dof6Mask, DofMap};
use sepika_core::model::{MassMethod, MemberLoad, MemberLoadKind};
use sepika_job::{compute::compute_time_history, AnalysisSettings};
use sepika_solver::common::constraint::Reducer;
use sepika_solver::dynamic::damping::{Damping, DampingAccumulation};
use sepika_solver::dynamic::timehistory::{
    nonlinear_time_history_with_force_observer, GroundMotion, NewmarkCfg, NonlinearThCfg,
};

#[path = "fixtures/asymmetric_column_model.rs"]
mod fixture;

const DT_S: f64 = 0.01;
const MASS: f64 = 20.0;
#[test]
fn nonlinear_j_face_does_not_check_the_rounded_right_cut_at_a_point_load() {
    let length_mm = 8_395.6;
    let face_j_mm = 498.3;
    let point_mm = length_mm - face_j_mm;
    let xi = 1.0 - face_j_mm / length_mm;
    assert_eq!(xi, point_mm / length_mm);
    assert!(xi * length_mm > point_mm);
    assert_nonlinear_j_face_cut(length_mm, face_j_mm, point_mm, 0.0, false);
}

#[test]
fn nonlinear_j_face_does_not_take_a_point_load_left_limit_at_a_different_face() {
    let length_mm = 8_000.0;
    let face_j_mm = 262.375;
    let face_mm = 7_737.625_f64;
    let point_mm = face_mm.next_down();
    let xi = 1.0 - face_j_mm / length_mm;
    assert_eq!(length_mm - face_j_mm, face_mm);
    assert_eq!(xi * length_mm, point_mm);
    assert_nonlinear_j_face_cut(length_mm, face_j_mm, point_mm, -150e3, false);
}

#[test]
fn nonlinear_j_face_checks_the_rounded_cut_on_the_same_side_of_a_point_load() {
    let length_mm = 8_000.0;
    let face_j_mm = 262.375;
    let face_mm = 7_737.625;
    let point_mm = face_mm + 2.0_f64.powi(-36);
    let xi = 1.0 - face_j_mm / length_mm;
    assert_eq!(length_mm - face_j_mm, face_mm);
    assert_eq!(xi * length_mm, 7_737.624_999_999_999);
    assert!(xi * length_mm < face_mm && face_mm < point_mm);
    assert_nonlinear_j_face_cut(length_mm, face_j_mm, point_mm, -150e3, true);
}

fn assert_nonlinear_j_face_cut(
    length_mm: f64,
    face_j_mm: f64,
    point_mm: f64,
    recorded_n: f64,
    same_cut: bool,
) {
    let mut model = fixture::column_model();
    let xi = 1.0 - face_j_mm / length_mm;
    model.nodes[1].coord[2] = length_mm;
    model.nodes[1].restraint = Dof6Mask::FIXED;
    model.nodes[1].restraint.set_free(Dof::Uz);
    model.nodes[1].mass = Some([0.0, 0.0, MASS, 0.0, 0.0, 0.0]);
    model.mass_method = MassMethod::LumpedOnly;
    let elem = &mut model.elements[0];
    elem.rigid_zone.face_j = Some(face_j_mm);
    let id = elem.id;
    model.load_cases[0].nodal.clear();
    model.load_cases[0].member = vec![MemberLoad::manual(
        id,
        [0.0, 0.0, 1.0],
        MemberLoadKind::Point {
            a: point_mm,
            p: -150e3,
        },
    )];
    let wave = GroundMotion {
        dt: DT_S,
        accel_x: vec![0.0; 3],
        accel_y: None,
        accel_theta: None,
    };

    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);
    let mut observed = Vec::new();
    let response = nonlinear_time_history_with_force_observer(
        &model,
        &dofmap,
        &reducer,
        &wave,
        &NewmarkCfg::average_accel(),
        &Damping::MassProportional { h: 0.0, omega: 1.0 },
        DampingAccumulation::NonCumulative,
        &[0.0],
        &[0.0],
        NonlinearThCfg {
            apply_long_term: true,
            ..Default::default()
        },
        Some(&mut |step| {
            observed.push(step.step());
            let member = step.member(id).unwrap();
            let face = member.recorded_section_forces(xi);
            if same_cut {
                assert!((face.unwrap()[0] - recorded_n).abs() < 1e-7);
            } else {
                assert!(matches!(face, Err(reason) if reason.contains("切断側を確定できません")));
            }
            assert!((member.recorded_section_forces(0.0).unwrap()[0] + 150e3).abs() < 1e-7);
            assert!(member.recorded_section_forces(1.0).unwrap()[0].abs() < 1e-7);
        }),
    )
    .unwrap();
    assert_eq!(observed, [0, 1, 2]);
    let recorded = response.recording.unwrap();
    let peak = recorded.peak_member_forces[0].as_ref().unwrap();
    let (_, force) = peak.at.iter().find(|(at, _)| *at == xi).unwrap();
    assert!((force[0] - recorded_n).abs() < 1e-7);

    let result = compute_time_history(
        model,
        AnalysisSettings {
            th_nonlinear: true,
            th_apply_long_term: true,
            th_damping: 0.0,
            th_record_every: 2,
            ..Default::default()
        },
        wave,
    )
    .unwrap();
    let recording = result.recording.unwrap();
    assert_eq!(recording.frame_time, [0.0, 2.0 * DT_S]);
    assert_eq!(
        recording.peak_member_forces[0].as_ref().unwrap().at,
        peak.at
    );
}
