#[path = "fixtures/rc_column_axial_boundary_model.rs"]
mod rc_column;
#[path = "fixtures/rc_transversely_supported_column_model.rs"]
mod supported_column;

use sepika_core::ids::ElemId;
use sepika_core::model::Model;
use sepika_core::section_shape::SectionShape;
use sepika_design_jp::{
    run_member_design_checks_from_saved_response, CheckKind, CheckOutcome, LoadTerm,
    MemberDesignCheckOptions,
};
use sepika_element::frame::beam::MemberForces;

const COLUMN: ElemId = ElemId(0);
const EXCLUDED: &str = "材軸ねじりとそれを含む組合せは検定対象外";

fn run(model: &Model, forces: Vec<(f64, [f64; 6])>) -> Vec<(ElemId, f64, CheckOutcome)> {
    run_member_design_checks_from_saved_response(
        model,
        &[(COLUMN, MemberForces { at: forces })],
        &[],
        &MemberDesignCheckOptions {
            term: LoadTerm::Short,
            ..Default::default()
        },
    )
    .unwrap()
    .member_checks
}

#[test]
fn torsion_is_reported_only_at_the_affected_design_positions() {
    let model = supported_column::model(false);
    let negative_zero = (0.0, [0.0, 0.0, 0.0, -0.0, 0.0, 0.0]);
    let pure_mx_nmm = 100.0e6;
    let pure = (0.5, [0.0, 0.0, 0.0, pure_mx_nmm, 0.0, 0.0]);
    let mut combined = (1.0, [-100_000.0, 1000.0, 1000.0, -1.0e6, 0.0, 1.0e6]);
    let rows = run(&model, vec![negative_zero, pure, combined]);
    assert_eq!(rows.len(), 3, "{rows:?}");
    assert_eq!((rows[0].0, rows[0].1), (COLUMN, 0.0));
    assert!(
        matches!(&rows[0].2, CheckOutcome::Checked(result) if result.ok()),
        "{rows:?}"
    );
    assert_eq!((rows[1].0, rows[1].1), (COLUMN, 0.5));
    assert!(
        matches!(&rows[1].2, CheckOutcome::Skipped { reason } if reason.contains("Mx") && reason.contains(EXCLUDED)),
        "{rows:?}"
    );
    assert_eq!((rows[2].0, rows[2].1), (COLUMN, 1.0));
    assert!(
        matches!(&rows[2].2, CheckOutcome::Skipped { reason } if reason.contains("Mx") && reason.contains(EXCLUDED)),
        "{rows:?}"
    );

    let smallest_mx_nmm = f64::from_bits(1);
    combined.1[3] = smallest_mx_nmm;
    let rows = run(&model, vec![combined]);
    assert!(
        matches!(&rows[..], [(_, 1.0, CheckOutcome::Skipped { reason })]
            if reason.contains("Mx") && reason.contains(EXCLUDED)),
        "{rows:?}"
    );

    combined.1[3] = 0.0;
    let rows = run(&model, vec![combined]);
    assert!(
        matches!(&rows[..], [(_, 1.0, CheckOutcome::Checked(result))] if result.ok()),
        "{rows:?}"
    );
}

#[test]
fn torsion_diagnostics_and_independent_ng_coexist_at_the_same_position() {
    let model = supported_column::model(false);
    let without_torsion = [-30.0e6, 0.0, 0.0, 0.0, 0.0, 0.0];
    let baseline = run(&model, vec![(0.5, without_torsion)]);
    let [(_, _, CheckOutcome::Checked(baseline))] = &baseline[..] else {
        panic!("{baseline:?}");
    };
    assert!(!baseline.ok());
    for (mx, expected) in [
        (1.0e6, "作用"),
        (f64::NAN, "欠落"),
        (f64::INFINITY, "欠落"),
        (f64::NEG_INFINITY, "欠落"),
    ] {
        let mut forces = without_torsion;
        forces[3] = mx;
        let rows = run(&model, vec![(0.5, forces)]);
        let [(_, 0.5, CheckOutcome::Checked(result)), (_, 0.5, CheckOutcome::Skipped { reason })] =
            &rows[..]
        else {
            panic!("{rows:?}");
        };
        assert_eq!(result.ratio(), baseline.ratio());
        assert!(result
            .components
            .iter()
            .all(|component| component.ratio > 1.0));
        assert!(
            reason.contains("Mx") && reason.contains(EXCLUDED) && reason.contains(expected),
            "{reason}"
        );
    }
}

#[test]
fn rc_provision_ng_remains_even_under_pure_torsion() {
    let mut model = supported_column::model(false);
    let Some(SectionShape::RcColumnRect { rebar, .. }) = &mut model.sections[0].shape else {
        unreachable!()
    };
    rebar.hoop.pitch = 125.0;
    let rows = run(&model, vec![(0.5, [0.0, 0.0, 0.0, 100.0e6, 0.0, 0.0])]);
    assert!(
        matches!(&rows[..],
            [(_, 0.5, CheckOutcome::Checked(result)), (_, 0.5, CheckOutcome::Skipped { reason })]
            if !result.ok()
                && result.components.len() == 1
                && result.components[0].kind == CheckKind::Provision
                && result.components[0].detail.contains("帯筋間隔")
                && reason.contains("Mx") && reason.contains(EXCLUDED)),
        "{rows:?}"
    );
}
