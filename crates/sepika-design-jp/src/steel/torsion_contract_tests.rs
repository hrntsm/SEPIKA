use super::*;
use crate::{CheckResult, LoadTerm};
use sepika_core::ids::SectionId;
use sepika_core::model::PropertyBasis;

fn forces() -> MemberForcesAt {
    MemberForcesAt {
        pos: 0.5,
        n: Some(-50_000.0),
        qy: Some(0.0),
        qz: Some(0.0),
        mx: Some(0.0),
        my: Some(0.0),
        mz: Some(50_000_000.0),
    }
}

fn context(kind: MemberKind) -> DesignCtx {
    DesignCtx {
        kind,
        term: LoadTerm::Long,
        length: 6000.0,
        steel_beam_moment_diagram: SteelBeamMomentDiagram::InteriorMaximum,
        lk_y: Some(6000.0),
        lk_z: Some(6000.0),
        column_lateral_buckling_length: Some(Ok(6000.0)),
        ..Default::default()
    }
}

fn checked(section: &Section, ctx: &DesignCtx) -> CheckResult {
    SteelDesign
        .check(&forces(), section, &test_support::mat("SN400B"), ctx)
        .unwrap_checked()
}

fn assert_same_result(actual: &CheckResult, expected: &CheckResult) {
    assert_eq!(actual.basis, expected.basis);
    assert_eq!(actual.detail, expected.detail);
    assert_eq!(actual.components, expected.components);
}

#[test]
fn asd2019_h_uses_current_shape_j_instead_of_saved_cache() {
    for kind in [MemberKind::Girder, MemberKind::Column] {
        let ctx = context(kind);
        for root_r in [0.0, 13.0] {
            let mut section = SectionShape::SteelH {
                height: 400.0,
                width: 200.0,
                web_thick: 8.0,
                flange_thick: 13.0,
                root_r: Some(root_r),
            }
            .to_section(SectionId(416), "横座屈J算定元".into());
            let mut supplied = section.clone();
            supplied.property_basis.j = PropertyBasis::Supplied;
            supplied.j = 358_981.333_333_333_3;
            let expected = checked(&supplied, &ctx);
            assert_eq!(section.property_basis.j, PropertyBasis::Shape);
            for cache_mm4 in [0.0, 1.0, 1e12, f64::NAN] {
                section.j = cache_mm4;
                assert_same_result(&checked(&section, &ctx), &expected);
            }
            supplied.j *= 10.0;
            assert_ne!(checked(&supplied, &ctx).ratio(), expected.ratio());
        }
    }
}

#[test]
fn asd2019_h_preserves_supplied_j_without_shape() {
    for kind in [MemberKind::Girder, MemberKind::Column] {
        let ctx = context(kind);
        let mut section = test_support::h_section(400.0, 200.0, 8.0, 13.0);
        section.property_basis.j = PropertyBasis::Supplied;
        section.thickness = Some(13.0);
        section.shape = None;
        let unverified = |section: &Section| {
            let (outcome, incomplete) = SteelDesign.check_with_incomplete(
                &forces(),
                section,
                &test_support::mat("SN400B"),
                &ctx,
            );
            if kind == MemberKind::Column {
                assert!(incomplete
                    .is_some_and(|reason| reason.contains("局部座屈の幅厚比条件は未確認")));
            }
            outcome.unwrap_checked().ratio()
        };
        let expected = unverified(&section);
        section.j *= 10.0;
        assert_ne!(unverified(&section), expected);
    }
}

#[test]
fn asd2019_h_skips_unresolved_j_with_its_reason() {
    for kind in [MemberKind::Girder, MemberKind::Column] {
        for (basis, cache_mm4, remove_shape, expected_reason) in [
            (PropertyBasis::PendingShape, 1e12, false, "未算定"),
            (PropertyBasis::Shape, 1e12, true, "形状が未設定"),
            (PropertyBasis::Supplied, f64::NAN, false, "有限な非負値"),
            (PropertyBasis::Supplied, -1.0, false, "有限な非負値"),
            (
                PropertyBasis::Supplied,
                f64::INFINITY,
                false,
                "有限な非負値",
            ),
        ] {
            let mut section = test_support::h_section(400.0, 200.0, 8.0, 13.0);
            section.property_basis.j = basis;
            section.j = cache_mm4;
            if remove_shape {
                section.thickness = Some(13.0);
                section.shape = None;
            }
            match SteelDesign.check(
                &forces(),
                &section,
                &test_support::mat("SN400B"),
                &context(kind),
            ) {
                CheckOutcome::Skipped { reason } => {
                    assert!(reason.contains("鋼横座屈検定"), "{reason}");
                    assert!(reason.contains(&section.name), "{reason}");
                    assert!(reason.contains(expected_reason), "{reason}");
                }
                CheckOutcome::Checked(_) => panic!("未解決Jで検定済みにしない"),
            }
        }
    }
}

#[test]
fn checks_that_do_not_use_j_accept_unresolved_j() {
    {
        let mut section = test_support::h_section(400.0, 200.0, 8.0, 13.0);
        let ctx = context(MemberKind::Brace);
        let expected = checked(&section, &ctx);
        for basis in [PropertyBasis::PendingShape, PropertyBasis::Supplied] {
            section.property_basis.j = basis;
            section.j = f64::NAN;
            assert_same_result(&checked(&section, &ctx), &expected);
        }
    }
    for kind in [MemberKind::Girder, MemberKind::Column] {
        let mut section = SectionShape::SteelBox {
            height: 400.0,
            width: 300.0,
            thick: 12.0,
            horizontal_thick: 12.0,
            corner_r: Some(30.0),
        }
        .to_section(SectionId(416), "J不要Box".into());
        let ctx = context(kind);
        let expected = checked(&section, &ctx);
        section.property_basis.j = PropertyBasis::PendingShape;
        section.j = f64::NAN;
        assert_same_result(&checked(&section, &ctx), &expected);
    }
}

#[test]
fn asd2019_requires_j_for_valid_girder_spans_and_columns_above_the_threshold() {
    for kind in [MemberKind::Girder, MemberKind::Column] {
        for lb_mm in [5e-10, 1e-9, 2e-9] {
            let mut ctx = context(kind);
            if kind == MemberKind::Column {
                ctx.column_lateral_buckling_length = Some(Ok(lb_mm));
            } else {
                ctx.lb = Some(lb_mm);
            }
            let mut section = test_support::h_section(400.0, 200.0, 8.0, 13.0);
            if kind == MemberKind::Girder && lb_mm <= 1e-9 {
                assert!(matches!(
                    SteelDesign.check(&forces(), &section, &test_support::mat("SN400B"), &ctx),
                    CheckOutcome::Skipped { reason } if reason.contains("有限な正値")
                ));
                continue;
            }
            let expected = checked(&section, &ctx);
            for (basis, cache_mm4, reason_fragment) in [
                (PropertyBasis::PendingShape, 1e12, "未算定"),
                (PropertyBasis::Supplied, f64::NAN, "有限な非負値"),
                (PropertyBasis::Supplied, -1.0, "有限な非負値"),
            ] {
                section.property_basis.j = basis;
                section.j = cache_mm4;
                let outcome =
                    SteelDesign.check(&forces(), &section, &test_support::mat("SN400B"), &ctx);
                if lb_mm <= 1e-9 {
                    assert_same_result(&outcome.unwrap_checked(), &expected);
                } else {
                    assert!(
                        matches!(outcome, CheckOutcome::Skipped { reason }
                            if reason.contains(reason_fragment)),
                        "{kind:?}, lb={lb_mm}"
                    );
                }
            }
        }
    }
}
