use std::f64::consts::FRAC_PI_4;

use approx::assert_relative_eq;
use sepika_core::model::RcWingShearMethod;
use sepika_core::section_shape::{
    CircleColumnHoop, CircleColumnHoopKind, RcCircleColumnRebar, RcRectColumnRebar, RebarSize,
    RectColumnHoop, SectionShape,
};
use sepika_design_jp::secondary::holding_capacity::MemberRank;
use sepika_design_jp::secondary::rc_column_ds::{
    evaluate_rc_column_direction, RcColumnDsInput, RcColumnDsShearActions, RcColumnDsShearInterval,
    RcColumnDsShearSection,
};
use sepika_design_jp::secondary::rc_column_shape::ColumnShearSection;

fn rect() -> SectionShape {
    SectionShape::RcColumnRect {
        b: 400.0,
        d: 600.0,
        rebar: RcRectColumnRebar {
            main_dia: RebarSize::DiameterMm(16.0),
            x: vec![3],
            y: vec![3],
            cover: 40.0,
            hoop: RectColumnHoop {
                dia: RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs_x: 2,
                legs_y: 2,
            },
        },
    }
}

fn circle(kind: CircleColumnHoopKind) -> SectionShape {
    SectionShape::RcColumnCircle {
        d: 400.0,
        rebar: RcCircleColumnRebar {
            main_dia: RebarSize::DiameterMm(16.0),
            count: 20,
            cover: 30.0,
            hoop: CircleColumnHoop {
                kind,
                dia: RebarSize::DiameterMm(10.0),
                pitch: 100.0,
            },
        },
    }
}

fn input(sections: &[RcColumnDsShearSection]) -> RcColumnDsInput<'_> {
    RcColumnDsInput {
        strong_axis: true,
        height_ratio: Some(5.0),
        shear_section: ColumnShearSection::Body,
        wing_shear_method: RcWingShearMethod::default(),
        fc_mpa: 24.0,
        hoop_yield_mpa: Some(345.0),
        max_compression_n: Some(200_000.0),
        table_shear_n: Some(60_000.0),
        shear_actions: Some(RcColumnDsShearActions {
            max_moment_nmm: 65_040_000.0,
            max_shear_n: 60_000.0,
            sections,
            intervals: &[],
            both_ends_hinged: false,
            circular_spiral_applicable: true,
        }),
        bond_confirmed: false,
        continuous_main_bars_without_hinges: true,
        detailed_bond_confirmed: false,
        compression_confirmed: true,
        brittle_confirmed: false,
    }
}

#[test]
fn rectangular_column_uses_directional_bj_and_total_section_for_table_ratios() {
    let strong = evaluate_rc_column_direction(&rect(), input(&[])).unwrap();
    let weak = evaluate_rc_column_direction(
        &rect(),
        RcColumnDsInput {
            strong_axis: false,
            ..input(&[])
        },
    )
    .unwrap();
    assert_relative_eq!(strong.tau_over_fc.unwrap(), 0.013_178_703_215_603_585);
    assert_relative_eq!(weak.tau_over_fc.unwrap(), 0.013_923_698_134_224_45);
    assert_relative_eq!(strong.pt_percent.unwrap(), 0.251_327_412_287_183_47);
    assert_relative_eq!(strong.sigma_over_fc.unwrap(), 0.034_722_222_222_222_224);
    assert_eq!(strong.candidate, Some(MemberRank::FA));
    assert_eq!(strong.confirmed, None);
}

#[test]
fn shear_check_preserves_the_gravity_load_and_uses_the_least_favorable_axial_force() {
    let sections = [
        RcColumnDsShearSection {
            axial_n: 200_000.0,
            gravity_shear_n: -40_000.0,
            total_shear_n: 60_000.0,
        },
        RcColumnDsShearSection {
            axial_n: 0.0,
            gravity_shear_n: -40_000.0,
            total_shear_n: 60_000.0,
        },
    ];
    let result = evaluate_rc_column_direction(&rect(), input(&sections)).unwrap();
    let check = result.shear.unwrap();
    assert_eq!(check.factor, 1.25);
    assert_eq!(check.required_n, 165_000.0);
    assert_relative_eq!(check.capacity_n, 378_097.751_841_202_26);
    assert_eq!(check.section_index, 1);
    assert_eq!(result.confirmed, Some(MemberRank::FA));

    let mut both_ends_hinged = input(&sections);
    both_ends_hinged
        .shear_actions
        .as_mut()
        .unwrap()
        .both_ends_hinged = true;
    both_ends_hinged.continuous_main_bars_without_hinges = false;
    let result = evaluate_rc_column_direction(&rect(), both_ends_hinged).unwrap();
    let check = result.shear.unwrap();
    assert_eq!(check.factor, 1.10);
    assert_relative_eq!(check.required_n, 150_000.0);
    assert_eq!(result.confirmed, None);
}

#[test]
fn inadequate_margin_does_not_replace_an_independent_failure_or_resolve_rank() {
    let sections = [RcColumnDsShearSection {
        axial_n: 0.0,
        gravity_shear_n: -300_000.0,
        total_shear_n: 60_000.0,
    }];
    let mut input = input(&sections);
    let result = evaluate_rc_column_direction(&rect(), input).unwrap();
    assert!(!result.shear.unwrap().passes());
    assert_eq!(result.candidate, Some(MemberRank::FA));
    assert_eq!(result.confirmed, None);

    input.table_shear_n = None;
    input.max_compression_n = Some(3_200_000.0);
    assert_eq!(
        evaluate_rc_column_direction(&rect(), input)
            .unwrap()
            .confirmed,
        Some(MemberRank::FD)
    );
}

#[test]
fn a_tension_section_holds_the_shear_check_without_replacing_axial_force_with_zero() {
    let sections = [RcColumnDsShearSection {
        axial_n: -10_000.0,
        gravity_shear_n: 0.0,
        total_shear_n: 60_000.0,
    }];
    let result = evaluate_rc_column_direction(&rect(), input(&sections)).unwrap();
    assert!(result.shear.unwrap_err().contains("引張軸力"));
    assert_eq!(result.confirmed, None);
}

#[test]
fn circular_column_uses_distinct_table_and_arakawa_min_reinforcement_ratios() {
    let sections = [RcColumnDsShearSection {
        axial_n: FRAC_PI_4 * 400.0 * 400.0 * 30.0 * 0.10,
        gravity_shear_n: 0.0,
        total_shear_n: 60_000.0,
    }];
    let mut input = input(&sections);
    input.fc_mpa = 30.0;
    input.shear_actions.as_mut().unwrap().max_moment_nmm = 36_778_892.421_732_38;
    let result =
        evaluate_rc_column_direction(&circle(CircleColumnHoopKind::SingleSpiral), input).unwrap();
    assert_relative_eq!(result.pt_percent.unwrap(), 0.96);
    assert_relative_eq!(result.tau_over_fc.unwrap(), 0.021_037_765_512_551_96);
    let check = result.shear.unwrap();
    assert_relative_eq!(check.capacity_n, 239_766.019_216_929_18, epsilon = 1e-8);
    assert_eq!(check.required_n, 75_000.0);
    assert_eq!(result.candidate, Some(MemberRank::FB));
    assert_eq!(result.confirmed, None);
}

#[test]
fn circular_column_span_bounds_are_inclusive_and_outside_values_stay_unconfirmed() {
    let sections = [RcColumnDsShearSection {
        axial_n: 0.0,
        gravity_shear_n: 0.0,
        total_shear_n: 60_000.0,
    }];
    let section = circle(CircleColumnHoopKind::SingleSpiral);
    for (ratio, in_range) in [(1.849, false), (1.85, true), (2.45, true), (2.451, false)] {
        let mut input = input(&sections);
        input.shear_actions.as_mut().unwrap().max_moment_nmm =
            ratio * 60_000.0 * 306.490_770_181_103_2;
        let result = evaluate_rc_column_direction(&section, input).unwrap();
        assert_eq!(result.shear.is_ok(), in_range, "r={ratio}");
    }
}

#[test]
fn circular_column_preserves_the_concrete_strength_and_compression_ratio_bounds() {
    let section = circle(CircleColumnHoopKind::SingleSpiral);
    for (fc, axial_ratio, in_range) in [
        (20.99, 0.0, false),
        (21.0, 0.0, true),
        (55.0, 0.10, true),
        (55.01, 0.0, false),
        (30.0, 0.100_01, false),
    ] {
        let sections = [RcColumnDsShearSection {
            axial_n: FRAC_PI_4 * 400.0 * 400.0 * fc * axial_ratio,
            gravity_shear_n: 0.0,
            total_shear_n: 60_000.0,
        }];
        let mut input = input(&sections);
        input.fc_mpa = fc;
        input.shear_actions.as_mut().unwrap().max_moment_nmm = 36_778_892.421_732_38;
        let result = evaluate_rc_column_direction(&section, input).unwrap();
        assert_eq!(
            result.shear.is_ok(),
            in_range,
            "Fc={fc}, N/AgFc={axial_ratio}"
        );
    }
}

#[test]
fn a_welded_closed_circle_withholds_the_spiral_shear_check() {
    let result =
        evaluate_rc_column_direction(&circle(CircleColumnHoopKind::WeldedClosed), input(&[]))
            .unwrap();
    assert!(result.shear.unwrap_err().contains("一重スパイラル筋"));
    assert_eq!(result.confirmed, None);
}

#[test]
fn verified_absence_of_shear_demand_is_distinct_from_missing_force_data() {
    let sections = [RcColumnDsShearSection {
        axial_n: 10_000.0,
        gravity_shear_n: 0.0,
        total_shear_n: 0.0,
    }];
    let mut input = input(&sections);
    input.table_shear_n = Some(0.0);
    input.bond_confirmed = true;
    let actions = input.shear_actions.as_mut().unwrap();
    actions.max_moment_nmm = 0.0;
    actions.max_shear_n = 0.0;
    let result = evaluate_rc_column_direction(&rect(), input).unwrap();
    assert!(result.shear_demand_absent);
    assert_eq!(result.confirmed, Some(MemberRank::FA));

    input.shear_actions = None;
    let result = evaluate_rc_column_direction(&rect(), input).unwrap();
    assert!(!result.shear_demand_absent);
    assert_eq!(result.confirmed, None);
}

#[test]
fn only_detailed_bond_confirmation_can_set_aside_the_table_pt_limit() {
    let mut shape = rect();
    let SectionShape::RcColumnRect { rebar, .. } = &mut shape else {
        unreachable!();
    };
    rebar.main_dia = RebarSize::DiameterMm(25.0);
    rebar.x = vec![5];
    let mut input = input(&[]);
    input.bond_confirmed = true;
    let result = evaluate_rc_column_direction(&shape, input).unwrap();
    assert_eq!(result.candidate, Some(MemberRank::FC));

    input.detailed_bond_confirmed = true;
    let result = evaluate_rc_column_direction(&shape, input).unwrap();
    assert_eq!(result.candidate, Some(MemberRank::FA));
    assert!(result.pt_percent.unwrap() > 1.0);
    assert_eq!(result.confirmed, None);
}

#[test]
fn varying_shear_can_be_checked_when_the_table_shear_ratio_is_unavailable() {
    let intervals = [RcColumnDsShearInterval {
        axial_n: [200_000.0, 1_000_000.0, 0.0],
        gravity_shear_n: [-40_000.0, 0.0, 0.0],
        total_shear_n: [10_000.0, 200_000.0, -200_000.0],
    }];
    let mut input = input(&[]);
    input.table_shear_n = None;
    input.shear_actions.as_mut().unwrap().intervals = &intervals;
    let result = evaluate_rc_column_direction(&rect(), input).unwrap();
    assert_eq!(result.tau_over_fc, None);
    assert_eq!(result.candidate, None);
    let check = result.shear.unwrap();
    let (interval, position) = check.interval_section.unwrap();
    assert_eq!(interval, 0);
    assert_relative_eq!(position, 0.439_485_821_437_6, epsilon = 1e-10);
    assert_relative_eq!(check.required_n, 164_084.508_548, epsilon = 1e-5);
    assert_relative_eq!(check.capacity_n, 428_643.776_977, epsilon = 1e-5);
}

#[test]
fn varying_gravity_and_earthquake_shear_are_checked_on_both_sides_of_each_sign_change() {
    let intervals = [RcColumnDsShearInterval {
        axial_n: [1_500_000.0, 4_000_000.0, -4_000_000.0],
        gravity_shear_n: [-20_000.0, 40_000.0, 0.0],
        total_shear_n: [0.0, -440_000.0, 480_000.0],
    }];
    let mut input = input(&[]);
    let actions = input.shear_actions.as_mut().unwrap();
    actions.intervals = &intervals;
    actions.max_shear_n = 100_833.333_333_333_33;
    actions.max_moment_nmm = 109_303_333.333_333_33;
    let check = evaluate_rc_column_direction(&rect(), input)
        .unwrap()
        .shear
        .unwrap();
    let (_, position) = check.interval_section.unwrap();
    assert_relative_eq!((position - 0.5).abs(), 1.0 / 30.0, epsilon = 1e-10);
    assert_relative_eq!(check.required_n, 125_666.666_666_666_67);
    assert_relative_eq!(check.capacity_n, 560_209.751_841_202_3);
}

#[test]
fn both_one_sided_section_values_at_a_point_load_are_retained() {
    let intervals = [
        RcColumnDsShearInterval {
            axial_n: [0.0; 3],
            gravity_shear_n: [-40_000.0, 0.0, 0.0],
            total_shear_n: [30_000.0, 0.0, 0.0],
        },
        RcColumnDsShearInterval {
            axial_n: [0.0; 3],
            gravity_shear_n: [-40_000.0, 0.0, 0.0],
            total_shear_n: [60_000.0, -40_000.0, 0.0],
        },
    ];
    let mut input = input(&[]);
    input.shear_actions.as_mut().unwrap().intervals = &intervals;
    let check = evaluate_rc_column_direction(&rect(), input)
        .unwrap()
        .shear
        .unwrap();
    assert_eq!(check.interval_section, Some((1, 0.0)));
    assert_eq!(check.required_n, 165_000.0);
}

#[test]
fn actual_shear_excess_can_govern_at_a_different_section_from_the_amplified_check() {
    let intervals = [RcColumnDsShearInterval {
        axial_n: [0.0; 3],
        gravity_shear_n: [-600_000.0, 600_000.0, 0.0],
        total_shear_n: [0.0, 1_600_000.0, -1_600_000.0],
    }];
    let mut input = input(&[]);
    let actions = input.shear_actions.as_mut().unwrap();
    actions.intervals = &intervals;
    actions.max_shear_n = 400_000.0;
    actions.max_moment_nmm = 433_600_000.0;
    let check = evaluate_rc_column_direction(&rect(), input)
        .unwrap()
        .shear
        .unwrap();
    assert_relative_eq!(check.interval_section.unwrap().1, 0.1625, epsilon = 1e-12);
    assert_eq!(check.raw.interval_section, Some((0, 0.5)));
    assert_eq!(check.raw.demand_n, 400_000.0);
    assert_relative_eq!(check.raw.capacity_n, 378_097.751_841_202_26);
    assert_relative_eq!(check.raw.ratio(), 1.057_927_475_241_896, epsilon = 1e-12);
    assert!(!check.raw.passes());

    let mut varying_axial = intervals;
    varying_axial[0].axial_n = [250_000.0, -1_000_000.0, 1_000_000.0];
    input.shear_actions.as_mut().unwrap().intervals = &varying_axial;
    let check = evaluate_rc_column_direction(&rect(), input)
        .unwrap()
        .shear
        .unwrap();
    assert_relative_eq!(check.capacity_n, 384_981.514_085_247_7, epsilon = 1e-6);
    assert_eq!(check.raw.interval_section, Some((0, 0.5)));
    assert_relative_eq!(check.raw.capacity_n, 378_097.751_841_202_26);
}

#[test]
fn interior_tension_is_rejected_even_if_both_interval_ends_are_in_compression() {
    let intervals = [RcColumnDsShearInterval {
        axial_n: [100_000.0, -1_000_000.0, 1_000_000.0],
        gravity_shear_n: [0.0; 3],
        total_shear_n: [60_000.0, 0.0, 0.0],
    }];
    let mut input = input(&[]);
    input.shear_actions.as_mut().unwrap().intervals = &intervals;
    let result = evaluate_rc_column_direction(&rect(), input).unwrap();
    assert!(result.shear.unwrap_err().contains("引張軸力"));
}

#[test]
fn unsupported_circular_table_geometry_cannot_prove_fd_from_its_shear_ratio() {
    let mut shape = circle(CircleColumnHoopKind::SingleSpiral);
    let SectionShape::RcColumnCircle { rebar, .. } = &mut shape else {
        unreachable!();
    };
    rebar.count = 18;
    let mut input = input(&[]);
    input.table_shear_n = Some(5_000_000.0);
    let result = evaluate_rc_column_direction(&shape, input).unwrap();
    assert_eq!(result.tau_over_fc, None);
    assert_eq!(result.confirmed, None);

    input.max_compression_n = Some(2_000_000.0);
    let result = evaluate_rc_column_direction(&shape, input).unwrap();
    assert_eq!(result.confirmed, Some(MemberRank::FD));
}

#[test]
fn missing_table_axial_force_does_not_hide_independent_evidence_for_fd() {
    let mut input = input(&[]);
    input.max_compression_n = None;
    assert_eq!(
        evaluate_rc_column_direction(&rect(), input)
            .unwrap()
            .candidate,
        None
    );
    input.table_shear_n = Some(1_000_000.0);
    let result = evaluate_rc_column_direction(&rect(), input).unwrap();
    assert_eq!(result.sigma_over_fc, None);
    assert_eq!(result.confirmed, Some(MemberRank::FD));
}

#[test]
fn 同じ応力度で内法比と脆性判定を独立に反映する() {
    let mut data = input(&[]);
    for (ratio, rank) in [
        (2.5, MemberRank::FA),
        (2., MemberRank::FB),
        (1.09, MemberRank::FC),
    ] {
        data.height_ratio = Some(ratio);
        let result = evaluate_rc_column_direction(&rect(), data).unwrap();
        assert_eq!(result.candidate, Some(rank));
        assert_eq!(result.confirmed, None);
    }
    data.brittle_confirmed = true;
    assert_eq!(
        evaluate_rc_column_direction(&rect(), data)
            .unwrap()
            .candidate,
        Some(MemberRank::FC)
    );
    assert_eq!(
        evaluate_rc_column_direction(&rect(), data)
            .unwrap()
            .confirmed,
        Some(MemberRank::FD)
    );
}

#[test]
fn missing_clear_height_keeps_fd_when_the_compression_limit_is_exceeded() {
    let mut input = input(&[]);
    input.height_ratio = None;
    assert_eq!(
        evaluate_rc_column_direction(&rect(), input)
            .unwrap()
            .candidate,
        None
    );
    input.max_compression_n = Some(3_200_000.0);
    assert_eq!(
        evaluate_rc_column_direction(&rect(), input)
            .unwrap()
            .confirmed,
        Some(MemberRank::FD)
    );
}

#[test]
fn multi_layer_column_with_detailed_bond_evidence_still_requires_shear_verification() {
    let mut shape = rect();
    let SectionShape::RcColumnRect { rebar, .. } = &mut shape else {
        unreachable!();
    };
    rebar.x = vec![3, 2];
    rebar.y = vec![4];
    let sections = [RcColumnDsShearSection {
        axial_n: 50_000.0,
        gravity_shear_n: 0.0,
        total_shear_n: 60_000.0,
    }];
    let mut input = input(&sections);
    input.detailed_bond_confirmed = true;
    let result = evaluate_rc_column_direction(&shape, input).unwrap();
    assert_eq!(result.pt_percent, None);
    assert_eq!(result.tau_over_fc, None);
    assert!(result.sigma_over_fc.is_some());
    assert!(result.shear.unwrap_err().contains("多段配筋"));
    assert_eq!(result.confirmed, None);

    input.max_compression_n = Some(3_200_000.0);
    let result = evaluate_rc_column_direction(&shape, input).unwrap();
    assert_eq!(result.confirmed, Some(MemberRank::FD));
}

#[test]
fn rectangular_column_checks_the_concrete_strength_range_for_arakawa_mean() {
    let sections = [RcColumnDsShearSection {
        axial_n: 0.0,
        gravity_shear_n: 0.0,
        total_shear_n: 60_000.0,
    }];
    for (fc, in_range) in [(17.99, false), (18.0, true), (60.0, true), (60.01, false)] {
        let mut input = input(&sections);
        input.fc_mpa = fc;
        let result = evaluate_rc_column_direction(&rect(), input).unwrap();
        assert_eq!(result.shear.is_ok(), in_range, "Fc={fc}");
    }
}

#[test]
fn 袖壁の面積と割増は種別表だけに使い参考のfdを採用しない() {
    let mut data = input(&[]);
    data.table_shear_n = Some(720_000.);
    let bare = evaluate_rc_column_direction(&rect(), data).unwrap();
    assert_eq!(bare.candidate, Some(MemberRank::FD));
    data.shear_section = ColumnShearSection::WithWings {
        gross_mm2: 300_000.,
        elastic_mm2: Some(190_000.),
    };
    let actual = evaluate_rc_column_direction(&rect(), data).unwrap();
    assert_relative_eq!(actual.tau_mpa.unwrap(), 2.4);
    assert_eq!(actual.candidate, Some(MemberRank::FA));
    assert_eq!(actual.confirmed, None);
    let reference = actual.elastic_reference.unwrap();
    assert_relative_eq!(reference.tau_over_fc, 0.15789473684210525);
    assert_eq!(reference.candidate, Some(MemberRank::FD));
    data.wing_shear_method = RcWingShearMethod::Amplified;
    let amplified = evaluate_rc_column_direction(&rect(), data).unwrap();
    assert_relative_eq!(amplified.tau_mpa.unwrap(), 2.88);
    assert_eq!(amplified.candidate, Some(MemberRank::FB));
    assert_eq!(amplified.elastic_reference, actual.elastic_reference);
    for result in [actual, amplified] {
        assert_eq!(result.pt_percent, bare.pt_percent);
        assert_eq!(result.sigma_over_fc, bare.sigma_over_fc);
    }
    data.shear_section = ColumnShearSection::Body;
    assert_eq!(evaluate_rc_column_direction(&rect(), data).unwrap(), bare);
    data.shear_section = ColumnShearSection::Unknown;
    let unknown = evaluate_rc_column_direction(&rect(), data).unwrap();
    assert_eq!(unknown.tau_over_fc, None);
    assert_eq!(unknown.candidate, None);
}

#[test]
fn 袖壁込みの平均せん断応力度の境界と保証設計は独立() {
    let sections = [RcColumnDsShearSection {
        axial_n: 200_000.,
        gravity_shear_n: 0.,
        total_shear_n: 60_000.,
    }];
    let mut data = input(&sections);
    let bare = evaluate_rc_column_direction(&rect(), data).unwrap();
    assert!(bare.shear.is_ok());
    data.shear_section = ColumnShearSection::WithWings {
        gross_mm2: 300_000.,
        elastic_mm2: None,
    };
    let with_wing = evaluate_rc_column_direction(&rect(), data).unwrap();
    assert_eq!(bare.shear, with_wing.shear);
    assert!(with_wing.elastic_reference.is_none());
    for (q, rank) in [
        (900_000., MemberRank::FB),
        (900_001., MemberRank::FC),
        (1_080_000., MemberRank::FC),
        (1_080_001., MemberRank::FD),
    ] {
        data.table_shear_n = Some(q);
        let result = evaluate_rc_column_direction(&rect(), data).unwrap();
        assert_eq!(result.candidate, Some(rank));
    }
}
