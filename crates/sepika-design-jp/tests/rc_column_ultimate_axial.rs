#[path = "fixtures/rc_column_axial_boundary_model.rs"]
mod fixture;

use std::f64::consts::PI;

use sepika_core::ids::ElemId;
use sepika_core::model::{default_combinations, default_load_cases, Model};
use sepika_design_jp::ultimate::{
    collect_rc_ultimate_checks, MemberDemand, UltimateCheck, UltimateShearOptions,
};

fn model(circle: bool) -> Model {
    let mut model = fixture::column_model(circle, 0.0);
    model.load_cases = default_load_cases();
    model.combinations = default_combinations();
    model.ultimate_gravity_combination = Some(0);
    model.elements[0].rigid_zone.face_i = Some(0.0);
    model.elements[0].rigid_zone.face_j = Some(0.0);
    model
}

fn check(model: &Model, range_n: Option<[f64; 2]>, shear_n: f64) -> UltimateCheck {
    let demand = MemberDemand {
        rc_column_axial_range_n: range_n,
        min_axial_for_shear_n: range_n.map(|[min, _]| min),
        ..MemberDemand::from_pushover(0.0, 0.0, 0.0, shear_n, 0.0, 0.0)
    };
    let options = UltimateShearOptions {
        include_bond: false,
        biaxial_bending: true,
        ..Default::default()
    };
    collect_rc_ultimate_checks(model, &[(ElemId(0), demand)], &options)
        .unwrap()
        .remove(0)
}

#[test]
fn confirmed_axial_limits_use_the_whole_rectangular_and_circular_section() {
    for (circle, gross_area_mm2) in [(false, 400.0 * 600.0), (true, PI * 300.0 * 300.0)] {
        let model = model(circle);
        let expected_steel_n = 8.0 * PI * 9.5 * 9.5 * 379.5;
        let expected_compression_n = gross_area_mm2 * 24.0 + expected_steel_n;
        let within = check(&model, Some([0.0, expected_compression_n - 1.0]), 40_000.0);
        let axial = within.axial_check.unwrap().unwrap();
        assert!((axial.capacity.nuc - expected_compression_n).abs() < 1e-6);
        assert!((axial.capacity.nut + expected_steel_n).abs() < 1e-6);
        assert!(axial.is_ok());
        assert_eq!(axial.tension_n, 0.0);
        assert!(axial.margins()[1].is_infinite());

        for range_n in [
            [0.0, expected_compression_n + 1.0],
            [-expected_steel_n - 1.0, 0.0],
            [-expected_steel_n - 1.0, expected_compression_n + 1.0],
        ] {
            let over = check(&model, Some(range_n), 40_000.0);
            let axial = over.axial_check.as_ref().unwrap().as_ref().unwrap();
            assert_eq!([axial.tension_n, axial.compression_n], range_n);
            assert!(!axial.is_ok());
            assert!(!over.ok && over.unchecked_reason.is_none(), "{over:?}");
            assert!(over.detail.contains("軸終局照査 NG"));
            assert!(over.biaxial_bending_margin.unwrap().is_infinite());
        }

        let at_limits = check(&model, Some([axial.capacity.nut, axial.capacity.nuc]), 0.0);
        let axial = at_limits.axial_check.unwrap().unwrap();
        assert_eq!(axial.margins(), [1.0; 2]);
        assert!(axial.is_ok());
    }
}

#[test]
fn confirmed_axial_check_uses_input_factor_or_one_and_rejects_unverified_ranges() {
    let mut model = model(false);
    let mut main = model.materials[1].clone();
    main.id = sepika_core::ids::MaterialId(2);
    main.name = "任意登録の主筋".into();
    main.fy = Some(600.0);
    model.sections[0].rebar_material = Some(main.id);
    model.materials.push(main);
    for (factor, expected_fy, expected_ok) in [(None, 600.0, false), (Some(1.2), 720.0, true)] {
        model.materials[2].strength_factor = factor;
        let result = check(&model, Some([-1_500_000.0, 4_000_000.0]), 40_000.0);
        let axial = result.axial_check.unwrap().unwrap();
        assert!((axial.capacity.nut + 8.0 * PI * 9.5 * 9.5 * expected_fy).abs() < 1e-6);
        assert_eq!(axial.is_ok(), expected_ok);
    }

    for range in [None, Some([1.0, -1.0]), Some([0.0, f64::INFINITY])] {
        let result = check(&model, range, 40_000.0);
        assert!(
            !result.ok && result.unchecked_reason.is_some(),
            "{result:?}"
        );
        assert!(result
            .axial_check
            .unwrap()
            .unwrap_err()
            .contains("実フェース間"));
    }
}

#[test]
fn unverified_axial_range_cannot_hide_a_confirmed_shear_failure() {
    let model = model(false);
    let demand = MemberDemand {
        min_axial_for_shear_n: Some(0.0),
        ..MemberDemand::from_pushover(0.0, 0.0, 0.0, 1_000_000.0, 0.0, 0.0)
    };
    let opts = UltimateShearOptions {
        include_bond: false,
        ..Default::default()
    };
    let result = collect_rc_ultimate_checks(&model, &[(ElemId(0), demand)], &opts)
        .unwrap()
        .remove(0);
    assert!(result.shear_margin < 1.0, "{result:?}");
    assert!(result.axial_check.unwrap().is_err());
    assert!(!result.ok && result.unchecked_reason.is_none());
}

#[test]
fn static_gravity_keeps_reference_capacities_without_an_independent_axial_verdict() {
    let model = model(false);
    let opts = UltimateShearOptions {
        include_bond: false,
        ..Default::default()
    };
    let check = |demand| collect_rc_ultimate_checks(&model, &[(ElemId(0), demand)], &opts);
    for n in [-1_000_000.0, 0.0, 5_760_000.0, 7_000_000.0] {
        let demand = MemberDemand {
            q_long: Some(0.0),
            ..MemberDemand::axial(n)
        };
        let result = check(demand).unwrap().remove(0);
        let capacity = result.axial.unwrap();
        assert_eq!(capacity.nuc, 5_760_000.0);
        assert!((capacity.nut + 8.0 * PI * 9.5 * 9.5 * 345.0).abs() < 1e-6);
        assert!(result.axial_check.is_none());
    }
    let result = check(MemberDemand::axial(0.0)).unwrap_err();
    assert!(result.contains("静的N/M/QL参照が不完全"));
}
