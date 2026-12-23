use std::f64::consts::FRAC_PI_4;

use approx::assert_relative_eq;
use sepika_core::model::RcWingShearMethod;
use sepika_core::section_shape::{
    CircleColumnHoop, CircleColumnHoopKind, RcCircleColumnRebar, RcRectColumnRebar, RebarSize,
    RectColumnHoop, SectionShape,
};
use sepika_design_jp::secondary::holding_capacity::MemberRank;
use sepika_design_jp::secondary::rc_column_ds::{
    evaluate_rc_column_direction, ColumnShearBasis, PrimaryColumnFace, RcColumnDsInput,
    RcColumnDsShearActions, RcColumnDsShearInterval, RcColumnDsShearSection,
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
        shear_conditions: Default::default(),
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
fn inadequate_margin_is_fd_even_when_unamplified_shear_passes() {
    let sections = [RcColumnDsShearSection {
        axial_n: 0.0,
        gravity_shear_n: -300_000.0,
        total_shear_n: 60_000.0,
    }];
    let mut input = input(&sections);
    let result = evaluate_rc_column_direction(&rect(), input).unwrap();
    assert!(!result.shear.unwrap().passes());
    assert_eq!(result.candidate, Some(MemberRank::FA));
    assert!(result.shear.unwrap().raw.passes());
    assert_eq!(result.confirmed, Some(MemberRank::FD));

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
    let tension = result.shear_reference.unwrap();
    let neutral = [RcColumnDsShearSection {
        axial_n: 0.,
        ..sections[0]
    }];
    let zero = evaluate_rc_column_direction(&rect(), input(&neutral))
        .unwrap()
        .shear
        .unwrap();
    assert_relative_eq!(
        zero.capacity_n - tension.capacity_n,
        790.41666666667,
        epsilon = 1e-6
    );
    assert_eq!(result.confirmed, Some(MemberRank::FD));
    assert_eq!(result.tension_reference_rank, result.candidate);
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
        wings: Default::default(),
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
        wings: Default::default(),
    };
    let with_wing = evaluate_rc_column_direction(&rect(), data).unwrap();
    assert!(with_wing.shear.is_err());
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

#[test]
fn 引張履歴のある圧縮断面は余裕不足でも参考とし独立したfdは残す() {
    let sections = [RcColumnDsShearSection {
        axial_n: 100_000.,
        gravity_shear_n: -300_000.,
        total_shear_n: 60_000.,
    }];
    let mut data = input(&sections);
    data.shear_conditions.tension_in_history = true;
    let check = evaluate_rc_column_direction(&rect(), data).unwrap();
    assert_eq!(check.confirmed, Some(MemberRank::FD));
    assert_eq!(check.tension_reference_rank, Some(MemberRank::FD));
    assert!(!check.shear_reference.unwrap().passes());
    data.brittle_confirmed = true;
    assert_eq!(
        evaluate_rc_column_direction(&rect(), data)
            .unwrap()
            .confirmed,
        Some(MemberRank::FD)
    );
}

#[test]
fn 袖壁の適用限界と梁際スリットの確認を柱本体へ置換しない() {
    use sepika_design_jp::secondary::rc_column_shape::ColumnWing;
    let sections = [RcColumnDsShearSection {
        axial_n: 100_000.,
        gravity_shear_n: 0.,
        total_shear_n: 60_000.,
    }];
    let valid = ColumnWing {
        length_mm: 1200.,
        thickness_mm: 150.,
        ratios: [Some(0.0025); 2],
        beam_slit: false,
    };
    let check = |wing: ColumnWing, confirmed: bool| {
        let mut data = input(&sections);
        data.shear_section = ColumnShearSection::WithWings {
            gross_mm2: 240000. + wing.length_mm * wing.thickness_mm,
            elastic_mm2: None,
            wings: [wing, Default::default()],
        };
        data.shear_conditions.slit_wing_anchorage = confirmed;
        evaluate_rc_column_direction(&rect(), data).unwrap().shear
    };
    let c = check(valid, false).unwrap();
    assert_eq!(c.capacity_n, c.wing_capacities_n.unwrap()[1]);
    let slit = ColumnWing {
        beam_slit: true,
        ..valid
    };
    assert!(check(slit, false).is_err());
    assert_eq!(check(slit, true).unwrap(), c);
    for w in [
        ColumnWing {
            length_mm: 1200.01,
            ..valid
        },
        ColumnWing {
            thickness_mm: 149.99,
            ..valid
        },
        ColumnWing {
            ratios: [Some(0.00249), Some(0.005)],
            ..valid
        },
        ColumnWing {
            ratios: [Some(0.0025), None],
            ..valid
        },
    ] {
        assert!(check(w, true).is_err());
    }
}

#[test]
fn 一次の両面で降伏軸力の小さい方を採り長期せん断と相殺しない() {
    let sections = [RcColumnDsShearSection {
        axial_n: 100_000.,
        gravity_shear_n: 30_000.,
        total_shear_n: 60_000.,
    }];
    let mut data = input(&sections);
    let face = PrimaryColumnFace {
        gravity_axial_n: 300_000.,
        seismic_axial_n: 0.,
        moment_nmm: 65_040_000.,
        shear_n: 60_000.,
    };
    let other = PrimaryColumnFace {
        gravity_axial_n: 100_000.,
        moment_nmm: 32_520_000.,
        ..face
    };
    let base = evaluate_rc_column_direction(&rect(), data)
        .unwrap()
        .shear
        .unwrap();
    for faces in [[face, other], [other, face]] {
        data.shear_conditions.basis = ColumnShearBasis::PrimaryYield {
            faces,
            main_strength_mpa: 379.5,
        };
        let c = evaluate_rc_column_direction(&rect(), data)
            .unwrap()
            .shear
            .unwrap();
        assert_relative_eq!(c.capacity_n, base.capacity_n, epsilon = 1e-6);
        assert_eq!(c.required_n, 75_000.);
        assert_eq!(c.yield_axial_n.unwrap(), faces.map(|f| f.gravity_axial_n));
    }
}

#[test]
fn 柱の確定種別と保有耐力の保留は付着と圧縮破壊と同時作用を区別する() {
    use sepika_design_jp::{
        secondary::rc_column_ds::{ColumnAdoption, ColumnRanks},
        ultimate::RcBondAdoption,
    };
    let sections = [RcColumnDsShearSection {
        axial_n: 0.,
        gravity_shear_n: -40_000.,
        total_shear_n: 60_000.,
    }];
    let check = input(&sections);
    let result = evaluate_rc_column_direction(&rect(), check).unwrap();
    let mut conditions = ColumnAdoption {
        adopted: true,
        compression_fd: false,
        simultaneous_actions: false,
        bond: &RcBondAdoption::Confirmed,
    };
    assert_eq!(
        result.confirmed_rank(&check, &conditions),
        Some(MemberRank::FA)
    );
    assert!(!result.holds_qu(&check, &conditions));
    conditions.simultaneous_actions = true;
    assert_eq!(result.confirmed_rank(&check, &conditions), None);
    assert!(result.holds_qu(&check, &conditions));
    conditions.simultaneous_actions = false;
    let bond = RcBondAdoption::Pending("未確認".into());
    conditions.bond = &bond;
    assert_eq!(result.confirmed_rank(&check, &conditions), None);
    conditions.compression_fd = true;
    let rank = result.confirmed_rank(&check, &conditions);
    assert_eq!(rank, Some(MemberRank::FD));
    assert!(result.holds_qu(&check, &conditions));
    let mut ranks = ColumnRanks::default();
    ranks.missing();
    ranks.record(&result, rank, false);
    assert_eq!(
        ranks.finish(vec!["別方向".into()]),
        (Some(MemberRank::FD), vec![])
    );
}
