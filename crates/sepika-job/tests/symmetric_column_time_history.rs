use sepika_core::dof::{Dof, Dof6Mask};
use sepika_core::model::{EndCondition, MassMethod};
use sepika_element::frame::beam::BeamElement;
use sepika_job::{compute::compute_time_history, AnalysisSettings};
use sepika_solver::common::member_response::ConfirmedLoadState;
use sepika_solver::dynamic::damping::Damping;
use sepika_solver::dynamic::timehistory::{GroundMotion, NewmarkCfg};
use sepika_solver::statics::analysis::Analysis;

#[path = "../../sepika-design-jp/tests/fixtures/steel_h_column_combined_model.rs"]
mod combined_column;

#[test]
fn confirmed_bending_response_is_available_at_an_unrecorded_time() {
    let mut model = combined_column::cantilever(0.0, 0.0, 0.0);
    model.load_cases.clear();
    model.elements[0].end_cond[1] = EndCondition::Pinned;
    model.nodes[1].restraint = Dof6Mask::FIXED;
    model.nodes[1].restraint.set_free(Dof::Ux);
    model.nodes[1].mass = Some([20.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
    model.mass_method = MassMethod::LumpedOnly;
    let stiffness = BeamElement::new(&model.elements[0], &model).local_stiffness();
    let displacement_mm = 259e6 / stiffness.get(5, 7).abs();
    let dt = 0.01_f64;
    let wave = GroundMotion {
        dt,
        accel_x: vec![
            0.0,
            -(4.0 / dt.powi(2) + stiffness.get(7, 7) / 20.0) * displacement_mm,
            16.0 / dt.powi(2) * displacement_mm,
        ],
        accel_y: None,
        accel_theta: None,
    };
    let column_id = model.elements[0].id;
    let mut confirmed_times = Vec::new();
    let result = Analysis::prepare(&model)
        .unwrap()
        .time_history_with_force_observer(
            &wave,
            NewmarkCfg::average_accel(),
            Damping::MassProportional { h: 0.0, omega: 1.0 },
            Some(2),
            Some(&mut |snapshot| {
                confirmed_times.push(snapshot.time_s());
                if snapshot.step() != 1 {
                    return;
                }
                let member = snapshot.member(column_id).unwrap();
                assert_eq!(member.member_id(), column_id);
                assert_eq!(
                    member.load_state(),
                    ConfirmedLoadState::TimeHistory {
                        step: 1,
                        time_s: dt,
                        applied_long_term: false,
                    }
                );
                let bounds = [0.0, 3000.0];
                let shorter = [0.0, 3_000.0_f64.next_down()];
                assert!(member.strong_bending_span(shorter, shorter).is_err());
                assert!(member.strong_bending_span([1.0, 3000.0], bounds).is_err());
                let span = member.strong_bending_span(bounds, bounds).unwrap();
                let recorded_mz = member.recorded_section_forces(0.0).unwrap()[5];
                assert!(span.monotonic && span.unverified_distribution.is_none());
                assert!((span.end_moments_nmm[0].abs() - 259e6).abs() < 1e-5);
                assert!((span.end_moments_nmm[0] - recorded_mz).abs() < 1e-5);
            }),
        )
        .unwrap();
    assert_eq!(confirmed_times, [0.0, dt, 2.0 * dt]);
    assert_eq!(result.recording.unwrap().frame_time, [0.0, 2.0 * dt]);

    let result = compute_time_history(
        model,
        AnalysisSettings {
            th_damping: 0.0,
            th_record_every: 2,
            ..Default::default()
        },
        wave,
    )
    .unwrap();
    let recording = result.recording.unwrap();
    assert_eq!(recording.frame_time, [0.0, 2.0 * dt]);
    let peak = recording.peak_member_forces[0].as_ref().unwrap();
    assert!((peak.at[0].1[5].abs() - 259e6).abs() < 1e-5);
}
