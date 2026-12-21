use super::test_support::{h_section, mat, rect_section};
use super::*;
use crate::{LoadTerm, SteelCompressionMethod};

#[test]
fn compression_uses_the_selected_method_for_girders_columns_and_braces() {
    let mut sec = rect_section(100.0, 200.0, "直接性能");
    sec.thickness = Some(10.0);
    let weak_radius_mm = (sec.iz / sec.area).sqrt();
    let mut material = mat("SS400");
    material.young = 210_000.0;

    for kind in [MemberKind::Girder, MemberKind::Column, MemberKind::Brace] {
        let moment_nmm = if kind == MemberKind::Brace {
            0.0
        } else {
            1.0e6
        };
        let forces =
            MemberForcesAt::from_local(0.5, [-500_000.0, 0.0, 0.0, 0.0, 0.0, moment_nmm]).unwrap();
        for (method, term, fc_mpa) in [
            (
                SteelCompressionMethod::Aij,
                LoadTerm::Long,
                42.527_028_741_583,
            ),
            (
                SteelCompressionMethod::Notice1024,
                LoadTerm::Long,
                41.538_461_538_462,
            ),
            (
                SteelCompressionMethod::Notice1024,
                LoadTerm::Short,
                62.307_692_307_692,
            ),
        ] {
            let context = DesignCtx {
                kind,
                term,
                length: 4000.0,
                lk_y: Some(4000.0),
                lk_z: Some(150.0 * weak_radius_mm),
                steel_compression_method: method,
                ..DesignCtx::default()
            };
            let result = SteelDesign
                .check(&forces, &sec, &material, &context)
                .unwrap_checked();
            let bending_limit_mpa = if term == LoadTerm::Long {
                235.0 / 1.5
            } else {
                235.0
            };
            let expected = 25.0 / fc_mpa + moment_nmm / (666_666.666_666_666_6 * bending_limit_mpa);
            assert!(
                (result.ratio() - expected).abs() < 1e-10,
                "{kind:?} {method:?}: {result:?}"
            );
            assert!(result.basis.contains(method.label()), "{result:?}");
        }
    }
}

#[test]
fn notice_checks_tension_for_an_allowed_design_grade_with_unconfirmed_notice_application() {
    let sec = h_section(400.0, 200.0, 8.0, 13.0);
    let material = mat("LY225");
    let context = DesignCtx {
        kind: MemberKind::Brace,
        length: 3000.0,
        lk_y: Some(3000.),
        lk_z: Some(3000.),
        steel_compression_method: SteelCompressionMethod::Notice1024,
        ..DesignCtx::default()
    };
    let forces = |n| MemberForcesAt::from_local(0.5, [n, 0.0, 0.0, 0.0, 0.0, 0.0]).unwrap();
    let compression = SteelDesign.check(&forces(-500_000.0), &sec, &material, &context);
    assert!(
        matches!(&compression, CheckOutcome::Skipped { reason }
            if reason.contains("告示第1024号") && reason.contains("LY225")),
        "{compression:?}"
    );
    assert!(SteelDesign
        .check(&forces(500_000.0), &sec, &material, &context)
        .unwrap_checked()
        .ok());
}

#[test]
fn notice_accepts_verified_590n_grade_plates_with_f440() {
    let plate = |thick| {
        SectionShape::SteelFlatBar {
            width: 150.0,
            thick,
        }
        .to_section(sepika_core::ids::SectionId(0), "鋼板".into())
    };
    for grade in ["SA440", "TMCP440"] {
        let material = mat(grade);
        let curve = steel_compression_curve(
            SteelCompressionMethod::Notice1024,
            440.0,
            &material,
            &plate(19.0),
        )
        .unwrap();
        assert!((curve.allowable(0.0, LoadTerm::Long) - 293.333_333_333_333_3).abs() < 1e-9);
        assert!((curve.allowable(150.0, LoadTerm::Short) - 62.307_692_307_692).abs() < 1e-9);
        assert!(steel_compression_curve(
            SteelCompressionMethod::Notice1024,
            440.0,
            &material,
            &plate(100.0)
        )
        .is_ok());
        for section in [
            plate(18.99),
            plate(100.01),
            h_section(400.0, 200.0, 19.0, 19.0),
        ] {
            assert!(steel_compression_curve(
                SteelCompressionMethod::Notice1024,
                440.0,
                &material,
                &section
            )
            .is_err());
        }
    }
}

#[test]
fn unavailable_compression_keeps_same_point_shear_failure_under_notice() {
    let sec = h_section(400.0, 200.0, 8.0, 13.0);
    let material = mat("LY225");
    let context = DesignCtx {
        kind: MemberKind::Column,
        length: 4000.0,
        lk_y: Some(4000.),
        lk_z: Some(4000.),
        steel_compression_method: SteelCompressionMethod::Notice1024,
        ..DesignCtx::default()
    };
    let forces =
        MemberForcesAt::from_local(0.5, [-671_744.0, 212_474.136_666_089_3, 0.0, 0.0, 0.0, 0.0])
            .unwrap();
    let outcomes: Vec<_> = SteelDesign
        .check_outcomes(&forces, &sec, &material, &context)
        .collect();
    let [CheckOutcome::Checked(failure), CheckOutcome::Skipped { reason }] = outcomes.as_slice()
    else {
        panic!("{outcomes:?}");
    };
    let [component] = failure.components.as_slice() else {
        panic!("{failure:?}");
    };
    assert_eq!(component.kind, CheckKind::Shear);
    assert!(component.detail.contains("式(5.24)"));
    assert!((component.ratio - 1.081_665_382_639_196_6).abs() < 1e-9);
    assert!(reason.contains("告示第1024号") && reason.contains("LY225"));
}

#[test]
fn unavailable_compression_keeps_failure_in_confirmed_pure_bending() {
    let box_section = SectionShape::SteelBox {
        height: 300.0,
        width: 300.0,
        thick: 12.0,
        horizontal_thick: 12.0,
        corner_r: Some(0.0),
    }
    .to_section(sepika_core::ids::SectionId(0), "BOX-300x300x12".into());
    let wide_flange = h_section(400.0, 200.0, 8.0, 13.0);
    for (section, grade, my_nmm, mz_nmm, expected) in [
        (box_section, "BCR295", 0.0, 500.0e6, 1.992_093_536_932_050_3),
        (wide_flange, "LY225", 50.0e6, 0.0, 2.108_752_833_563_985_4),
    ] {
        let material = mat(grade);
        let forces =
            MemberForcesAt::from_local(0.5, [-1000.0, 0.0, 0.0, 0.0, my_nmm, mz_nmm]).unwrap();
        for kind in [MemberKind::Girder, MemberKind::Column] {
            let context = DesignCtx {
                kind,
                length: 3000.0,
                lk_y: Some(3000.),
                lk_z: Some(3000.),
                steel_compression_method: SteelCompressionMethod::Notice1024,
                ..DesignCtx::default()
            };
            let outcomes: Vec<_> = SteelDesign
                .check_outcomes(&forces, &section, &material, &context)
                .collect();
            let [CheckOutcome::Checked(failure), CheckOutcome::Skipped { reason }] =
                outcomes.as_slice()
            else {
                panic!("{kind:?} {grade}: {outcomes:?}");
            };
            let [component] = failure.components.as_slice() else {
                panic!("{failure:?}");
            };
            assert_eq!(component.kind, CheckKind::Bending);
            assert!(component.detail.contains("曲げのみの独立照査"));
            assert!((component.ratio - expected).abs() < 1e-9, "{component:?}");
            assert!(reason.contains("告示第1024号") && reason.contains(grade));
        }
    }
}

#[test]
fn notice_uses_the_same_short_term_multiplier_on_both_sides_of_its_transition() {
    let material = mat("SS400");
    let section = rect_section(100.0, 200.0, "直接性能");
    let curve = steel_compression_curve(
        SteelCompressionMethod::Notice1024,
        235.0,
        &material,
        &section,
    )
    .unwrap();
    for (lambda, long_mpa, short_mpa) in [
        (59.920_159_645_272_09, 126.9, 190.35),
        (
            119.840_319_290_544_18,
            65.076_923_076_923,
            97.615_384_615_384_5,
        ),
        (150.0, 41.538_461_538_462, 62.307_692_307_692),
    ] {
        assert!((curve.allowable(lambda, LoadTerm::Long) - long_mpa).abs() < 1e-9);
        assert!((curve.allowable(lambda, LoadTerm::Short) - short_mpa).abs() < 1e-9);
    }
}
