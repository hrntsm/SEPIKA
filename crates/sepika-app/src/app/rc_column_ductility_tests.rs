use super::*;
use sepika_core::model::{LoadCaseKind, LoadCombination};
use sepika_core::result_contract::{ANALYSIS_CONTRACT_VERSION, DESIGN_CONTRACT_VERSION};
use sepika_design_jp::{RcColumnDuctilityApplicability, RcColumnDuctilityComparison};

include!("../../tests/support/rc_column_ductility_fixtures.rs");

#[test]
fn short_compression_reference_survives_ovika_without_becoming_the_governing_strength_check() {
    let mut app = short_column_app();
    different_governing_positions(&mut app);
    let bundle = app.current_design_results().unwrap();
    let expected_checks = serde_json::to_value(&bundle.member_checks).unwrap();
    let expected_forces =
        rmp_serde::to_vec_named(&bundle.combined(0).unwrap().member_forces).unwrap();
    let expected = bundle.rc_column_ductility_advisories.clone();
    let [column] = bundle.member_checks.as_slice() else {
        panic!("{bundle:?}")
    };
    let governing = column
        .positions
        .iter()
        .filter_map(|row| match &row.outcome {
            sepika_design_jp::CheckOutcome::Checked(result) => Some((row.xi, result.ratio())),
            _ => None,
        })
        .max_by(|a, b| a.1.total_cmp(&b.1))
        .unwrap();
    assert_eq!(governing.0, 0.0);
    let [advisory] = expected.as_slice() else {
        panic!("{expected:?}")
    };
    assert_eq!(advisory.elem, column.elem);
    assert_eq!(
        advisory.applicability,
        RcColumnDuctilityApplicability::Undetermined
    );
    assert_eq!(
        advisory.positions[1],
        (0.5, RcColumnDuctilityComparison::Unavailable)
    );
    assert_eq!(
        advisory.positions[2],
        (
            1.0,
            RcColumnDuctilityComparison::Compared {
                compression_n_per_mm2: 12.5,
                standard_n_per_mm2: 8.0,
                exceeds_standard: true,
            }
        )
    );

    let path =
        std::env::temp_dir().join(format!("sepika-1392-current-{}.ovika", std::process::id()));
    app.save_project_to(path.clone());
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let mut loaded = App::default();
    loaded.open_project_from(path.clone());
    std::fs::remove_file(path).unwrap();
    let bundle = loaded.current_design_results().unwrap();
    assert_eq!(bundle.rc_column_ductility_advisories, expected);
    assert_eq!(
        serde_json::to_value(&bundle.member_checks).unwrap(),
        expected_checks
    );

    let (mut old_results, path) = super::result_contract_tests::restore(
        &app,
        Some(ANALYSIS_CONTRACT_VERSION),
        Some(DESIGN_CONTRACT_VERSION - 1),
        "rc-column-ductility",
    );
    std::fs::remove_file(path).unwrap();
    assert!(old_results.require_selected_static_input().is_ok());
    assert!(old_results.current_design_results().is_none());
    assert_eq!(
        rmp_serde::to_vec_named(
            &old_results
                .core
                .scoped
                .results
                .as_ref()
                .unwrap()
                .combined(0)
                .unwrap()
                .member_forces
        )
        .unwrap(),
        expected_forces,
    );
    old_results.run_design_check();
    let rechecked = old_results.current_design_results().unwrap();
    assert_eq!(rechecked.rc_column_ductility_advisories, expected);
    assert_eq!(
        serde_json::to_value(&rechecked.member_checks).unwrap(),
        expected_checks
    );
}
