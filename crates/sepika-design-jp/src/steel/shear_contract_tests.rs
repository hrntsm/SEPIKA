use super::test_support::{h_section, mat};
use super::{SteelBeamMomentDiagram, SteelDesign};
use crate::{
    CheckKind, CheckOutcome, DesignCheck, DesignCtx, LoadTerm, MemberForcesAt, MemberKind,
};
use sepika_core::ids::SectionId;
use sepika_core::model::Section;
use sepika_core::section_shape::SectionShape;

#[test]
fn flange_effective_width_changes_column_centroid_and_same_point_stress() {
    let section = h_section(400.0, 260.0, 10.0, 6.0);
    let mut forces = MemberForcesAt {
        pos: 0.5,
        n: Some(-80_000.0),
        qy: Some(100_000.0),
        qz: Some(0.0),
        mx: Some(0.0),
        my: Some(0.0),
        mz: Some(60e6),
    };
    let ctx = DesignCtx {
        kind: MemberKind::Column,
        term: LoadTerm::Short,
        length: 3000.0,
        lk_y: Some(1.0),
        lk_z: Some(1.0),
        column_lateral_buckling_length: Some(Ok(1.0)),
        ..Default::default()
    };
    for (moment_nmm, centroid, translated) in [
        (60e6, "図心 y=-12.9871", "M=61038965.0292"),
        (-60e6, "図心 y=12.9871", "M=-61038965.0292"),
    ] {
        forces.mz = Some(moment_nmm);
        let result = SteelDesign
            .check(&forces, &section, &mat("SN400B"), &ctx)
            .unwrap_checked();
        let [axial, shear] = result.components.as_slice() else {
            panic!("{result:?}")
        };
        assert!(
            axial.detail.contains(centroid) && axial.detail.contains(translated),
            "{axial:?}"
        );
        assert!(axial.detail.contains("A=6567.0712 mm²"), "{axial:?}");
        // 残存フランジとウェブの矩形積分による手計算。fbは1 mmの横座屈長でFに収束する。
        assert!(
            (axial.ratio - 0.416_132_533_586_278_2).abs() < 1e-8,
            "{axial:?}"
        );
        assert!(
            (shear.ratio - 0.448_124_036_522_348_67).abs() < 1e-10,
            "{shear:?}"
        );
        assert!(shear.detail.contains("σ=95.3795 N/mm²"), "{shear:?}");
    }
}

#[test]
fn excessive_web_width_keeps_beam_bending_and_excludes_shear_from_evaluation() {
    let section = h_section(400.0, 200.0, 4.0, 13.0);
    let mut forces = MemberForcesAt {
        pos: 0.5,
        n: Some(0.0),
        qy: Some(60_000.0),
        qz: Some(0.0),
        mx: Some(0.0),
        my: Some(0.0),
        mz: Some(20e6),
    };
    let ctx = DesignCtx {
        kind: MemberKind::Girder,
        term: LoadTerm::Short,
        length: 3000.0,
        lb: Some(1.0),
        steel_beam_moment_diagram: SteelBeamMomentDiagram::InteriorMaximum,
        ..Default::default()
    };
    let material = mat("SN400B");
    assert!(
        matches!(SteelDesign.check(&forces, &section, &material, &ctx),
        CheckOutcome::Skipped { reason } if reason.contains("ウェブのせん断を含む照査は未算定")
            && reason.contains("算定できた曲げ検定比") && reason.contains("有効断面"))
    );
    forces.qy = Some(700_000.0);
    let rows = SteelDesign
        .check_outcomes(&forces, &section, &material, &ctx)
        .collect::<Vec<_>>();
    assert!(
        matches!(rows.as_slice(), [CheckOutcome::Checked(result), CheckOutcome::Skipped { reason }]
        if matches!(result.components.as_slice(), [shear] if shear.kind == CheckKind::Shear && shear.ratio > 1.0
            && shear.detail.contains("材料許容上限")) && reason.contains("ウェブのせん断を含む照査は未算定"))
    );
    forces.qy = Some(60_000.0);
    forces.mz = Some(500e6);
    let rows = SteelDesign
        .check_outcomes(&forces, &section, &material, &ctx)
        .collect::<Vec<_>>();
    assert!(
        matches!(rows.as_slice(), [CheckOutcome::Checked(result), CheckOutcome::Skipped { .. }]
        if result.components.iter().all(|c| c.kind == CheckKind::Bending && c.ratio > 1.0))
    );
    forces.mz = Some(20e6);
    forces.qy = Some(0.0);
    let checked = SteelDesign
        .check(&forces, &section, &material, &ctx)
        .unwrap_checked();
    let bending = checked
        .components
        .iter()
        .find(|c| c.kind == CheckKind::Bending)
        .unwrap();
    assert!(bending.detail.contains("A=6334.1597 mm²"), "{bending:?}");
    assert!(
        (bending.ratio - 0.080_302_653_218_612_67).abs() < 1e-8,
        "{bending:?}"
    );
    forces.my = Some(1e6);
    assert!(
        matches!(SteelDesign.check(&forces, &section, &material, &ctx),
        CheckOutcome::Skipped { reason } if reason.contains("局部座屈"))
    );
}

#[test]
fn removal_of_web_material_can_put_the_opposite_flange_in_compression() {
    let section = h_section(400.0, 100.0, 2.0, 3.0);
    let forces = MemberForcesAt {
        pos: 0.5,
        n: Some(-10_000.0),
        qy: Some(0.0),
        qz: Some(0.0),
        mx: Some(0.0),
        my: Some(0.0),
        mz: Some(1_239_900.0),
    };
    let ctx = DesignCtx {
        kind: MemberKind::Column,
        term: LoadTerm::Short,
        length: 3000.0,
        lk_y: Some(1.0),
        lk_z: Some(1.0),
        column_lateral_buckling_length: Some(Ok(1.0)),
        ..Default::default()
    };
    let result = SteelDesign
        .check(&forces, &section, &mat("SN400B"), &ctx)
        .unwrap_checked();
    let bending = &result.components[0];
    assert!(bending.detail.contains("A=841.9717 mm²"), "{bending:?}");
    assert!(bending.detail.contains("M=1239900.0000"), "{bending:?}");
    assert!(
        (bending.ratio - 0.086_138_811_822_139_7).abs() < 1e-8,
        "{bending:?}"
    );
}

#[test]
fn changing_flange_compression_does_not_accept_a_smaller_axial_bending_ratio() {
    let section = h_section(400.0, 500.0, 2.0, 3.0);
    let material = mat("SN400B");
    let ctx = DesignCtx {
        kind: MemberKind::Column,
        term: LoadTerm::Long,
        length: 3000.0,
        lk_y: Some(3000.0),
        lk_z: Some(3000.0),
        column_lateral_buckling_length: Some(Ok(20_000.0)),
        ..Default::default()
    };
    for mz in [4_336_096.5, -4_336_096.5] {
        let forces = MemberForcesAt::from_local(0.5, [-24_000.0, 0.0, 0.0, 0.0, 0.0, mz]).unwrap();
        // 反対フランジ内縁の応力度は全断面・片側控除・両側控除の順に -0.317, +0.120, -0.184 MPa（圧縮正）。
        let outcome = SteelDesign.check(&forces, &section, &material, &ctx);
        assert!(
            matches!(&outcome, CheckOutcome::Skipped { reason }
            if reason.contains("有効断面の圧縮フランジを確定できません")),
            "{outcome:?}"
        );
    }
}

#[test]
fn effective_bending_cannot_use_a_larger_torsion_constant_from_another_section() {
    let original = h_section(400.0, 260.0, 10.0, 6.0);
    let material = mat("SN400B");
    for (kind, n, j_required) in [
        (
            MemberKind::Girder,
            0.0,
            "補剛区間の強軸曲げ分布を確認できず",
        ),
        (MemberKind::Column, -80_000.0, "テスト用の横座屈条件未確認"),
    ] {
        let mut ctx = DesignCtx {
            kind,
            term: LoadTerm::Long,
            length: 3000.0,
            lk_y: Some(3000.0),
            lk_z: Some(3000.0),
            lb: Some(15_000.0),
            steel_beam_moment_diagram: SteelBeamMomentDiagram::InteriorMaximum,
            column_lateral_buckling_length: Some(Ok(15_000.0)),
            ..Default::default()
        };
        let forces = MemberForcesAt::from_local(0.5, [n, 0.0, 0.0, 0.0, 0.0, 26e6]).unwrap();
        let cases = |section: &Section, context: &DesignCtx| {
            SteelDesign.check(&forces, section, &material, context)
        };
        let expected = cases(&original, &ctx).unwrap_checked();
        assert!(expected.ratio() > 1.2, "{expected:?}");
        let mut supplied = original.clone();
        supplied.property_basis.j = sepika_core::model::PropertyBasis::Supplied;
        assert_eq!(cases(&supplied, &ctx).unwrap_checked(), expected);

        supplied.j = original.j * 100.0;
        let incompatible = cases(&supplied, &ctx);
        assert!(
            matches!(&incompatible, CheckOutcome::Skipped { reason }
            if reason.contains("ねじり定数 J の供給値が現在の断面形状と一致しません")),
            "{incompatible:?}"
        );
        if kind == MemberKind::Column {
            let compression =
                MemberForcesAt::from_local(0.5, [-1_200_000.0, 0.0, 0.0, 0.0, 0.0, 26e6]).unwrap();
            let outcomes = SteelDesign
                .check_outcomes(&compression, &supplied, &material, &ctx)
                .collect::<Vec<_>>();
            assert!(
                matches!(&outcomes[..], [CheckOutcome::Checked(axial), CheckOutcome::Skipped { reason }]
                if matches!(&axial.components[..], [c] if c.kind == CheckKind::Axial && c.ratio > 1.0)
                    && axial.basis.contains("独立照査") && !axial.basis.contains("せん断")
                    && reason.contains("ねじり定数 J の供給値")),
                "{outcomes:?}"
            );
        }

        ctx.steel_beam_moment_diagram = SteelBeamMomentDiagram::Unverified;
        ctx.column_lateral_buckling_length = Some(Err(j_required));
        let without_lateral_buckling = cases(&supplied, &ctx);
        assert!(
            matches!(&without_lateral_buckling, CheckOutcome::Skipped { reason }
            if reason.contains(j_required) && !reason.contains("ねじり定数 J の供給値")),
            "{without_lateral_buckling:?}"
        );
    }
}

#[test]
fn compression_precheck_keeps_independent_h_web_failure() {
    let section = h_section(400.0, 200.0, 8.0, 13.0);
    let forces = MemberForcesAt {
        pos: 0.5,
        n: Some(-1.0),
        qy: Some(400_000.0),
        qz: Some(0.0),
        mx: Some(0.0),
        my: Some(0.0),
        mz: Some(0.0),
    };
    for (kind, expected) in [
        (MemberKind::Girder, 1.381_955_431_570_912_6),
        (MemberKind::Column, 1.478_027_199_541_083_2),
    ] {
        for buckling_length in [0.0, 20_000.0] {
            let outcomes = SteelDesign
                .check_outcomes(
                    &forces,
                    &section,
                    &mat("SN400B"),
                    &DesignCtx {
                        kind,
                        term: LoadTerm::Long,
                        length: 3000.0,
                        lk_y: Some(buckling_length),
                        lk_z: (buckling_length > 0.0).then_some(buckling_length),
                        ..Default::default()
                    },
                )
                .collect::<Vec<_>>();
            let CheckOutcome::Checked(failure) = &outcomes[0] else {
                panic!("{outcomes:?}")
            };
            let kinds = failure
                .components
                .iter()
                .map(|c| c.kind)
                .collect::<Vec<_>>();
            if buckling_length == 0.0 {
                assert_eq!(kinds, vec![CheckKind::Shear]);
                assert!(
                    matches!(outcomes.as_slice(), [_, CheckOutcome::Skipped { reason }] if reason.contains("圧縮材の強軸・弱軸の座屈長さ"))
                );
            } else {
                assert_eq!(kinds, vec![CheckKind::Provision, CheckKind::Shear]);
            }
            let shear = failure
                .components
                .iter()
                .find(|c| c.kind == CheckKind::Shear)
                .unwrap();
            assert!((shear.ratio - expected).abs() < 1e-12, "{outcomes:?}");
        }
    }
}

#[test]
fn invalid_lateral_buckling_length_keeps_independent_h_web_failure() {
    let outcomes = SteelDesign
        .check_outcomes(
            &MemberForcesAt {
                pos: 0.5,
                n: Some(0.0),
                qy: Some(400_000.0),
                qz: Some(0.0),
                mx: Some(0.0),
                my: Some(0.0),
                mz: Some(100_000.0),
            },
            &h_section(400.0, 200.0, 8.0, 13.0),
            &mat("SN400B"),
            &DesignCtx {
                kind: MemberKind::Girder,
                term: LoadTerm::Long,
                length: 3500.0,
                node_span_mm: Some(3000.0),
                lb: Some(-1.0),
                ..Default::default()
            },
        )
        .collect::<Vec<_>>();
    let [CheckOutcome::Checked(failure), CheckOutcome::Skipped { reason }] = outcomes.as_slice()
    else {
        panic!("{outcomes:?}");
    };
    let [shear] = failure.components.as_slice() else {
        panic!("{failure:?}");
    };
    assert_eq!(shear.kind, CheckKind::Shear);
    assert!((shear.ratio - 1.381_955_431_570_912_6).abs() < 1e-12);
    assert!(reason.contains("横座屈長さが負"));
}

fn shear_ratio(section: &Section, qy_n: f64, qz_n: f64, kind: MemberKind) -> Option<f64> {
    let result = SteelDesign
        .check(
            &MemberForcesAt {
                pos: 0.0,
                n: Some(0.0),
                qy: Some(qy_n),
                qz: Some(qz_n),
                mx: Some(0.0),
                my: Some(0.0),
                mz: Some(0.0),
            },
            section,
            &mat("SN400B"),
            &DesignCtx {
                term: LoadTerm::Short,
                kind,
                ..Default::default()
            },
        )
        .unwrap_checked();
    result
        .components
        .into_iter()
        .find(|component| component.kind == CheckKind::Shear)
        .map(|component| component.ratio)
}

#[test]
fn girder_and_column_use_their_web_shear_definitions() {
    let section = h_section(400.0, 200.0, 8.0, 13.0);
    let girder = shear_ratio(&section, 320_000.0, 0.0, MemberKind::Girder).unwrap();
    let column = shear_ratio(&section, 299_200.0, 0.0, MemberKind::Column).unwrap();
    assert!((girder - 100.0 * 3.0_f64.sqrt() / 235.0).abs() < 1e-12);
    assert!((column - girder).abs() < 1e-12);
}

#[test]
fn round_bar_shear_remains_unchecked() {
    let round = SectionShape::SteelRoundBar { dia: 100.0 }.to_section(SectionId(0), "丸鋼".into());
    let (section, qy, qz) = (&round, 0.0, 10_000.0);
    {
        for kind in [MemberKind::Girder, MemberKind::Column] {
            let outcome = SteelDesign.check(
                &MemberForcesAt {
                    pos: 0.5,
                    n: Some(0.0),
                    qy: Some(qy),
                    qz: Some(qz),
                    mx: Some(0.0),
                    my: Some(0.0),
                    mz: Some(0.0),
                },
                section,
                &mat("SN400B"),
                &DesignCtx {
                    kind,
                    ..Default::default()
                },
            );
            assert!(
                matches!(outcome, CheckOutcome::Skipped { reason } if reason.contains("照査条件"))
            );
        }
    }
}

#[test]
fn h_beam_and_column_combine_web_and_flange_shear() {
    let section = h_section(400.0, 200.0, 8.0, 13.0);
    let forces = MemberForcesAt {
        pos: 0.5,
        n: Some(0.0),
        qy: Some(450_000.0),
        qz: Some(10_000.0),
        mx: Some(0.0),
        my: Some(0.0),
        mz: Some(0.0),
    };
    for kind in [MemberKind::Girder, MemberKind::Column] {
        let rows = SteelDesign
            .check_outcomes(
                &forces,
                &section,
                &mat("SN400B"),
                &DesignCtx {
                    kind,
                    term: LoadTerm::Short,
                    column_lateral_buckling_length: Some(Ok(3000.0)),
                    ..Default::default()
                },
            )
            .collect::<Vec<_>>();
        let [CheckOutcome::Checked(result)] = rows.as_slice() else {
            panic!("{rows:?}")
        };
        let shear = result
            .components
            .iter()
            .find(|c| c.kind == CheckKind::Shear)
            .unwrap();
        assert!(shear.ratio > 1.0);
        assert!(shear.detail.contains("ベクトル和"));
        let flange = shear_ratio(&section, 0.0, 365_000.0, kind).unwrap();
        assert!((flange - 105.28846153846153 * 3.0_f64.sqrt() / 235.).abs() < 1e-12);
    }
}

#[test]
fn circular_pipe_shear_uses_the_resultant_in_either_direction() {
    let section = SectionShape::SteelPipe {
        outer_dia: 200.0,
        thick: 10.0,
    }
    .to_section(SectionId(0), "円形鋼管".into());
    let expected = 200_000.0 * 3.0_f64.sqrt() / (std::f64::consts::PI * 1900.0 * 235.0);
    for kind in [MemberKind::Girder, MemberKind::Column] {
        for (qy_n, qz_n) in [(100_000.0, 0.0), (0.0, 100_000.0), (60_000.0, -80_000.0)] {
            assert!((shear_ratio(&section, qy_n, qz_n, kind).unwrap() - expected).abs() < 1e-12);
        }
    }
}

#[test]
fn pipe_and_h_web_combine_concurrent_axial_and_shear_stresses() {
    let pipe = SectionShape::SteelPipe {
        outer_dia: 200.0,
        thick: 10.0,
    }
    .to_section(SectionId(0), "円形鋼管".into());
    let h = h_section(400.0, 200.0, 8.0, 13.0);
    for (section, shear_area, directional_ratios) in [
        (&pipe, std::f64::consts::PI * 950.0, [0.6, -0.8]),
        (&h, 2992.0, [1.0, 0.0]),
    ] {
        for kind in [MemberKind::Girder, MemberKind::Column] {
            let [qy, qz] = directional_ratios.map(|v| v * 188.0 * shear_area / 3.0_f64.sqrt());
            let forces = MemberForcesAt {
                pos: 0.5,
                n: Some(188.0 * section.area),
                qy: Some(qy),
                qz: Some(qz),
                mx: Some(0.0),
                my: Some(0.0),
                mz: Some(0.0),
            };
            let result = SteelDesign
                .check(
                    &forces,
                    section,
                    &mat("SN400B"),
                    &DesignCtx {
                        kind,
                        term: LoadTerm::Short,
                        ..Default::default()
                    },
                )
                .unwrap_checked();
            assert!(
                (result.ratio() - 1.131_370_849_898_476).abs() < 1e-12,
                "{result:?}"
            );
            assert!(!result.ok());
            assert!(result
                .components
                .iter()
                .any(|c| c.detail.contains("式(5.24)")));
        }
    }
}

#[test]
fn pipe_bending_and_shear_has_no_pass_without_verified_same_point_stresses() {
    let pipe = SectionShape::SteelPipe {
        outer_dia: 200.0,
        thick: 10.0,
    }
    .to_section(SectionId(0), "円形鋼管".into());
    for kind in [MemberKind::Girder, MemberKind::Column] {
        let ctx = DesignCtx {
            kind,
            term: LoadTerm::Short,
            ..Default::default()
        };
        let mut forces = MemberForcesAt {
            pos: 0.0,
            n: Some(0.0),
            qy: Some(15_000.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
            mz: Some(1.0e6),
        };
        let outcome = SteelDesign.check(&forces, &pipe, &mat("SN400B"), &ctx);
        assert!(matches!(outcome, CheckOutcome::Skipped { reason } if reason.contains("式(5.24)")));
        forces.mz = Some(100e6);
        let failure = SteelDesign
            .check(&forces, &pipe, &mat("SN400B"), &ctx)
            .unwrap_checked();
        assert!(!failure.ok());
        assert!(failure.basis.contains("式(5.24)"));
    }
}

#[test]
fn h_web_bending_and_shear_uses_the_interior_web_edge() {
    let section = h_section(400.0, 200.0, 8.0, 13.0);
    let forces = MemberForcesAt {
        pos: 0.5,
        n: Some(0.0),
        qy: Some(0.8 * 235.0 / 3.0_f64.sqrt() * 2992.0),
        qz: Some(0.0),
        mx: Some(0.0),
        my: Some(0.0),
        mz: Some(200_000_000.0),
    };
    for kind in [MemberKind::Girder, MemberKind::Column] {
        let result = SteelDesign
            .check(
                &forces,
                &section,
                &mat("SN400B"),
                &DesignCtx {
                    kind,
                    term: LoadTerm::Short,
                    length: 3_000.0,
                    steel_beam_moment_diagram: SteelBeamMomentDiagram::InteriorMaximum,
                    column_lateral_buckling_length: Some(Ok(1.0)),
                    ..Default::default()
                },
            )
            .unwrap_checked();
        assert!(!result.ok());
        assert!(
            (result.ratio() - 1.058_424_999_375_795).abs() < 1e-12,
            "{result:?}"
        );
    }
}

#[test]
fn h_column_checks_tension_bending_and_weak_shear_envelope() {
    let result = SteelDesign
        .check(
            &MemberForcesAt {
                pos: 0.5,
                n: Some(1_000_000.0),
                qy: Some(0.0),
                qz: Some(15_000.0),
                mx: Some(0.0),
                my: Some(0.0),
                mz: Some(200e6),
            },
            &h_section(400.0, 200.0, 8.0, 13.0),
            &mat("SN400B"),
            &DesignCtx {
                kind: MemberKind::Column,
                term: LoadTerm::Short,
                column_lateral_buckling_length: Some(Ok(1000.0)),
                ..Default::default()
            },
        )
        .unwrap_checked();
    assert!(!result.ok());
    assert_eq!(result.components[0].kind, CheckKind::AxialBending);
    assert!(result
        .components
        .iter()
        .any(|c| c.kind == CheckKind::Shear && c.detail.contains("包絡")));
}

#[test]
fn missing_axial_and_weak_shear_do_not_hide_confirmed_web_shear_exceedance() {
    let sec = h_section(400.0, 200.0, 8.0, 13.0);
    let ctx = DesignCtx {
        kind: MemberKind::Column,
        term: LoadTerm::Short,
        lk_y: Some(3000.),
        lk_z: Some(3000.),
        length: 3000.0,
        ..Default::default()
    };
    let forces = MemberForcesAt::from_components(
        0.5,
        [None, Some(1e6), None, Some(0.0), Some(0.0), Some(0.0)],
    )
    .unwrap();
    let checks: Vec<_> = SteelDesign
        .check_outcomes(&forces, &sec, &mat("SN400B"), &ctx)
        .collect();
    let [CheckOutcome::Checked(result), CheckOutcome::Skipped { reason }] = checks.as_slice()
    else {
        panic!("{checks:?}");
    };
    let [shear] = result.components.as_slice() else {
        panic!("{result:?}")
    };
    assert_eq!(shear.kind, CheckKind::Shear);
    assert!(shear.ratio.is_finite() && shear.ratio > 1.0, "{shear:?}");
    assert!(
        reason.contains("軸力") && reason.contains("せん断力が欠落"),
        "{reason}"
    );
}

#[test]
fn axial_brace_does_not_require_unrelated_shear_and_bending_components() {
    let sec = SectionShape::SteelPipe {
        outer_dia: 200.0,
        thick: 10.0,
    }
    .to_section(SectionId(0), "鋼管".into());
    let ctx = DesignCtx {
        kind: MemberKind::Brace,
        term: LoadTerm::Short,
        ..Default::default()
    };
    let forces =
        MemberForcesAt::from_components(0.5, [Some(100_000.0), None, None, Some(0.0), None, None])
            .unwrap();
    let result = SteelDesign
        .check(&forces, &sec, &mat("STK400"), &ctx)
        .unwrap_checked();
    let [axial] = result.components.as_slice() else {
        panic!("{result:?}")
    };
    assert_eq!(axial.kind, CheckKind::Axial);
    let expected = 100_000.0 / (1900.0 * std::f64::consts::PI * 235.0);
    assert!((axial.ratio - expected).abs() < 1e-12, "{axial:?}");
}

#[test]
fn general_sections_use_local_shear_area_overrides_and_keep_stiffness_areas() {
    use sepika_core::model::{SteelDesignAttr, SteelShearCombination};
    let mut sec = super::test_support::rect_section(200., 300., "一般断面");
    sec.as_y = 3000.;
    sec.as_z = 5000.;
    let forces = MemberForcesAt::from_local(0.5, [0., -15000., 12000., 0., 0., 0.]).unwrap();
    let mut ctx = DesignCtx::default();
    let stress = |ctx: &DesignCtx| super::shear_component(&forces, &sec, ctx, 1.).map(|s| s.ratio);
    assert_eq!(stress(&ctx), Some(5.));
    let mut attr = SteelDesignAttr {
        elem: sepika_core::ids::ElemId(0),
        lk_y_direct: None,
        lk_z_direct: None,
        lb_direct: None,
        lateral_brace_count: None,
        column_lateral_buckling_end_supports: None,
        shear_areas_mm2: [Some(2500.), None],
    };
    assert!(!attr.is_empty());
    ctx.steel_shear_combination = SteelShearCombination::AbsoluteSum;
    for (areas, expected) in [
        ([Some(2500.), None], Some(10.)),
        ([None, Some(6000.)], Some(5.)),
        ([Some(2500.), Some(6000.)], Some(8.)),
        ([Some(0.), None], None),
        ([None, Some(f64::NAN)], None),
    ] {
        attr.shear_areas_mm2 = areas;
        ctx.steel_attr = Some(attr.clone());
        assert_eq!(stress(&ctx), expected);
    }
    sec.thickness = Some(12.);
    attr.shear_areas_mm2 = [Some(2500.), Some(6000.)];
    ctx.steel_attr = Some(attr);
    ctx.term = LoadTerm::Short;
    ctx.length = 3000.;
    let combined =
        MemberForcesAt::from_local(0.5, [600000., -15000., 12000., 0., 20e6, 30e6]).unwrap();
    for kind in [MemberKind::Column, MemberKind::Girder] {
        ctx.kind = kind;
        let result = SteelDesign
            .check(&combined, &sec, &mat("SN400B"), &ctx)
            .unwrap_checked();
        let shear = result
            .components
            .iter()
            .find(|c| c.kind == CheckKind::Shear)
            .unwrap();
        // 軸力と二軸曲げは各10 N/mm²、せん断は絶対値和で8 N/mm²。
        assert!(
            (shear.ratio - 0.14061882248390045).abs() < 1e-12,
            "{shear:?}"
        );
        assert!(shear.detail.contains("Ay=2500 mm²（直接指定）"));
        assert!(shear.detail.contains("Az=6000 mm²（直接指定）"));
    }
    assert_eq!([sec.as_y, sec.as_z], [3000., 5000.]);
}

#[test]
fn box_steel_beams_and_columns_use_the_selected_combination_for_shear_and_normal_stress() {
    use sepika_core::model::SteelShearCombination::{AbsoluteSum, Vector};
    let section = SectionShape::SteelBox {
        height: 300.,
        width: 200.,
        thick: 10.,
        horizontal_thick: 10.,
        corner_r: Some(25.),
    }
    .to_section(SectionId(0), "BOX".into());
    for kind in [MemberKind::Column, MemberKind::Girder] {
        for (method, tau_mpa) in [(Vector, 5.0), (AbsoluteSum, 7.0)] {
            for normal_mpa in [0.0_f64, 10.0] {
                let forces = MemberForcesAt {
                    pos: 0.5,
                    n: Some(normal_mpa * section.area),
                    qy: Some(-15000.),
                    qz: Some(12000.),
                    mx: Some(0.),
                    my: Some(0.),
                    mz: Some(0.),
                };
                let ctx = DesignCtx {
                    kind,
                    term: LoadTerm::Short,
                    length: 3000.,
                    steel_shear_combination: method,
                    ..Default::default()
                };
                let result = SteelDesign
                    .check(&forces, &section, &mat("SN400B"), &ctx)
                    .unwrap_checked();
                let shear = result
                    .components
                    .iter()
                    .find(|c| c.kind == CheckKind::Shear)
                    .unwrap();
                let expected = (normal_mpa.powi(2) + 3.0 * tau_mpa * tau_mpa).sqrt() / 235.0;
                assert!(
                    (shear.ratio - expected).abs() < 1e-12,
                    "{kind:?} {method:?} {shear:?}"
                );
                assert!(shear.detail.contains(method.label()));
            }
        }
    }
}

#[test]
fn 角形鋼管の直線二面と内法二面を方向別の板厚で評価する() {
    use sepika_core::model::BoxShearArea;
    let section = SectionShape::SteelBox {
        height: 300.,
        width: 200.,
        thick: 10.,
        horizontal_thick: 10.,
        corner_r: Some(25.),
    }
    .to_section(SectionId(0), "BOX".into());
    let mut ctx = DesignCtx::default();
    // 直線部の面積は 5000, 3000 mm²。内法では 5600, 3600 mm²。
    for (method, qy, qz) in [
        (BoxShearArea::Straight, 15000., -12000.),
        (BoxShearArea::Clear, 16800., 14400.),
    ] {
        assert_eq!(ctx.box_shear_area, method);
        let (tau, _) = super::box_shear_mpa(&section, &ctx, qy, qz).unwrap();
        assert_eq!(tau, 5.);
        let sum = DesignCtx {
            steel_shear_combination: sepika_core::model::SteelShearCombination::AbsoluteSum,
            box_shear_area: method,
            ..Default::default()
        };
        assert_eq!(super::box_shear_mpa(&section, &sum, qy, qz).unwrap().0, 7.);
        ctx.box_shear_area = BoxShearArea::Clear;
    }
}
