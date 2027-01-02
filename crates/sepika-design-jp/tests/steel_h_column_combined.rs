use sepika_core::ids::SectionId;
use sepika_core::model::{Model, PropertyBasis, Section};
use sepika_core::section_shape::SectionShape;
use sepika_design_jp::design_load::MemberLoadSource;
use sepika_design_jp::{
    CheckKind, CheckOutcome, DesignCheck, DesignCtx, LoadTerm, MemberForcesAt, MemberKind,
    SteelDesign,
};

#[path = "fixtures/steel_h_column_combined_model.rs"]
mod input;

fn with_forces<const N: usize>(
    original: &MemberForcesAt,
    pos: f64,
    changes: [(usize, f64); N],
) -> MemberForcesAt {
    let mut values = original.components();
    for (index, force) in changes {
        values[index] = force.is_finite().then_some(force);
    }
    MemberForcesAt::from_components(pos, values).unwrap()
}

fn section_forces(pos: f64, values: [f64; 6]) -> MemberForcesAt {
    MemberForcesAt::from_components(pos, values.map(|v| v.is_finite().then_some(v))).unwrap()
}

fn issue_forces() -> MemberForcesAt {
    section_forces(0.5, [77_000.0, 0.0, 365_000.0, 0.0, 0.0, 167e6])
}

const UNAVAILABLE: &str = "フランジ内の設計用公称応力度の分布を規準から確定できず";

#[test]
fn issue_1484_uses_the_larger_of_tension_and_lateral_buckling_checks() {
    let model = issue_model();
    // R0 の A=8192、Z=1148243.413333333、短期 ft=235、fb=192.39178419675545 から独立算定。
    for (term, n, mz, expected, details) in [
        (
            LoadTerm::Short,
            77_000.0,
            215e6,
            0.924_379_983_999_517_2,
            &[
                "A_N=8192.0000",
                "Zt=Zc=1148243.4133",
                "式(6.3)",
                "式(6.4)",
                "ft=235.0000",
                "fbX=192.3918",
                "引張側=0.8368",
                "曲げ圧縮側=0.9244",
            ],
        ),
        (
            LoadTerm::Long,
            77_000.0,
            215e6,
            1.386_569_975_999_275_8,
            &[
                "A_N=8192.0000",
                "Zt=Zc=1148243.4133",
                "式(6.3)",
                "式(6.4)",
                "ft=156.6667",
                "fbX=128.2612",
                "引張側=1.2552",
                "曲げ圧縮側=1.3866",
            ],
        ),
        (
            LoadTerm::Short,
            400_000.0,
            -44e6,
            0.370_840_536_907_217_36,
            &[
                "全断面引張",
                "A_N=8192.0000",
                "σt=48.8281",
                "σby(強軸)=38.3194",
                "σbz(弱軸)=0.0000",
                "最小応力度 σt-(σby+σbz)=10.5087",
                "Rt=(σt+σby+σbz)/ft=0.3708",
                "fbX=対象外（全断面引張）",
            ],
        ),
    ] {
        let forces = with_forces(
            &issue_forces(),
            issue_forces().position(),
            [(0, n), (5, mz), (2, 0.0)],
        );
        let outcome = check(
            &model,
            &model.sections[0],
            &forces,
            term,
            MemberKind::Column,
        );
        let CheckOutcome::Checked(result) = outcome else {
            panic!("{outcome:?}");
        };
        let component = &result.components[0];
        assert_eq!(component.kind, CheckKind::AxialBending);
        assert!((component.ratio - expected).abs() < 1e-12, "{result:?}");
        assert_eq!(result.ok(), expected <= 1.0, "{result:?}");
        for detail in details {
            assert!(component.detail.contains(detail), "{component:?}");
        }
    }
}

#[test]
fn issue_1998_biaxial_full_tension_uses_the_tension_ratio_for_both_terms_and_signs() {
    let model = issue_model();
    // A=8192 mm²、Zz=229648682.66666666/200、Zy=17349290.666666668/100 mm³。
    for (term, expected) in [
        (LoadTerm::Short, 0.407_631_543_790_674_1),
        (LoadTerm::Long, 0.611_447_315_686_011_1),
    ] {
        for (mz, my) in [
            (44e6, 1.5e6),
            (-44e6, 1.5e6),
            (44e6, -1.5e6),
            (-44e6, -1.5e6),
        ] {
            let forces = with_forces(
                &issue_forces(),
                issue_forces().position(),
                [(0, 400_000.0), (4, my), (5, mz), (2, 0.0)],
            );
            let outcome = check(
                &model,
                &model.sections[0],
                &forces,
                term,
                MemberKind::Column,
            );
            let CheckOutcome::Checked(result) = outcome else {
                panic!("{outcome:?}");
            };
            assert!(result.ok(), "{result:?}");
            let component = &result.components[0];
            assert!((component.ratio - expected).abs() < 1e-12, "{result:?}");
            assert!(result.basis.contains("全断面引張"), "{result:?}");
            assert!(result.basis.contains("Rt=(σt+σby+σbz)/ft"), "{result:?}");
            assert!(result.basis.contains("二軸への準用"), "{result:?}");
            for detail in [
                "全断面引張",
                "σt=48.8281",
                "σby(強軸)=38.3194",
                "σbz(弱軸)=8.6459",
                "最小応力度 σt-(σby+σbz)=1.8628",
                "Rt=(σt+σby+σbz)/ft=",
                "fbX=対象外（全断面引張）",
            ] {
                assert!(component.detail.contains(detail), "{component:?}");
            }
            assert!(!component.detail.contains("式(6.4)"), "{component:?}");
        }
    }
}

#[test]
fn issue_1998_uniaxial_full_tension_ignores_unknown_lateral_length_in_both_terms() {
    let model = issue_model();
    for (term, expected) in [
        (LoadTerm::Short, 0.370_840_536_907_217_36),
        (LoadTerm::Long, 0.556_260_805_360_826),
    ] {
        let forces = with_forces(
            &issue_forces(),
            issue_forces().position(),
            [(0, 400_000.0), (4, 0.0), (5, -44e6), (2, 0.0)],
        );
        let mut ctx = column_context(&model, term);
        ctx.column_lateral_buckling_length = Some(Err("横座屈長さは未算定です"));
        let outcome = SteelDesign.check(&forces, &model.sections[0], &model.materials[0], &ctx);
        let CheckOutcome::Checked(result) = outcome else {
            panic!("{outcome:?}");
        };
        assert!(result.ok(), "{result:?}");
        assert!((result.ratio() - expected).abs() < 1e-12, "{result:?}");
        assert!(result.basis.contains("全断面引張"), "{result:?}");
        assert!(!result.basis.contains("未算定"), "{result:?}");
        assert!(
            result.components[0]
                .detail
                .contains("Rt=(σt+σby+σbz)/ft=0."),
            "{result:?}"
        );
        assert!(!result.detail.contains("採用横座屈長さ"), "{result:?}");
    }
}

#[test]
fn issue_1998_zero_minimum_stress_is_full_tension_and_tiny_compression_keeps_the_old_biaxial_formula(
) {
    let model = issue_model();
    let section = &model.sections[0];
    let area = section.area;
    let z_strong = section.iy / (section.depth / 2.0);
    let z_weak = section.iz / (section.width / 2.0);
    let mz = 44e6;
    let my = 1.5e6;
    let strong_mpa = mz / z_strong;
    let weak_mpa = my / z_weak;
    let boundary_n = area * (strong_mpa + weak_mpa);
    // 短期 ft=235、既存の二軸曲げ式が使う短期 fb=192.39178419675545 N/mm²。
    for (n, is_full_tension) in [
        (boundary_n, true),
        (boundary_n + 1.0, true),
        (boundary_n - 1.0, false),
    ] {
        let forces = with_forces(
            &issue_forces(),
            issue_forces().position(),
            [(0, n), (4, my), (5, mz), (2, 0.0)],
        );
        let outcome = check(
            &model,
            section,
            &forces,
            LoadTerm::Short,
            MemberKind::Column,
        );
        let CheckOutcome::Checked(result) = outcome else {
            panic!("{outcome:?}");
        };
        let sigma_t = n / area;
        if is_full_tension {
            let expected = (sigma_t + strong_mpa + weak_mpa) / 235.0;
            assert!(result.ok(), "{result:?}");
            assert!((result.ratio() - expected).abs() < 1e-12, "{result:?}");
            assert!(result.basis.contains("全断面引張"), "{result:?}");
            assert!(result.components[0].detail.contains("Rt="), "{result:?}");
        } else {
            let expected = sigma_t / 235.0 + strong_mpa / 192.391_784_196_755_45 + weak_mpa / 235.0;
            assert!((result.ratio() - expected).abs() < 1e-12, "{result:?}");
            assert!(
                result.basis.contains("引張+曲げ: σt/ft+ΣσB/fb"),
                "{result:?}"
            );
            assert!(!result.basis.contains("全断面引張"), "{result:?}");
            assert!(!result.components[0].detail.contains("Rt="), "{result:?}");
        }
    }
}

#[test]
fn issue_1998_compression_remaining_biaxial_tension_keeps_the_existing_formula_and_unavailability()
{
    let model = issue_model();
    let forces = with_forces(
        &issue_forces(),
        issue_forces().position(),
        [(0, 100_000.0), (4, 1e6), (5, 100e6), (2, 0.0)],
    );
    // N/A=12.2070、強軸曲げ=87.0912、弱軸曲げ=5.7639 N/mm²。最小応力度は負で圧縮が残る。
    let outcome = check(
        &model,
        &model.sections[0],
        &forces,
        LoadTerm::Short,
        MemberKind::Column,
    );
    let CheckOutcome::Checked(result) = outcome else {
        panic!("{outcome:?}");
    };
    let expected = 12.207_031_25 / 235.0
        + 87.089_548_120_900_18 / 192.391_784_196_755_45
        + 5.763_924_411_741_559 / 235.0;
    assert!((result.ratio() - expected).abs() < 1e-12, "{result:?}");
    assert!(
        result.basis.contains("引張+曲げ: σt/ft+ΣσB/fb"),
        "{result:?}"
    );
    assert!(!result.basis.contains("全断面引張"), "{result:?}");

    let mut ctx = column_context(&model, LoadTerm::Short);
    ctx.column_lateral_buckling_length = Some(Err("横座屈長さは未算定です"));
    let outcome = SteelDesign.check(&forces, &model.sections[0], &model.materials[0], &ctx);
    assert!(
        matches!(&outcome, CheckOutcome::Skipped { reason } if reason.contains("横座屈長さは未算定です")),
        "{outcome:?}"
    );
}

#[test]
fn issue_1998_slender_web_with_biaxial_full_tension_has_no_compressed_plate_to_limit() {
    let model = issue_model();
    let section = rolled_h(200.0, 2.0, 0.0);
    let forces = with_forces(
        &issue_forces(),
        issue_forces().position(),
        [(0, 400_000.0), (4, 1e6), (5, 44e6), (2, 0.0)],
    );
    let outcome = check(
        &model,
        &section,
        &forces,
        LoadTerm::Short,
        MemberKind::Column,
    );
    let CheckOutcome::Checked(result) = outcome else {
        panic!("{outcome:?}");
    };
    assert!(result.ok(), "{result:?}");
    // A=5948 mm²、Zz=203491870.66666666/200、Zy=17333582.666666668/100 mm³。
    assert!(
        (result.ratio() - 0.494_738_783_771_852).abs() < 1e-12,
        "{result:?}"
    );
    assert!(result.basis.contains("全断面引張"), "{result:?}");
}

fn rolled_h(width: f64, web_thick: f64, root_r: f64) -> Section {
    SectionShape::SteelH {
        height: 400.0,
        width,
        web_thick,
        flange_thick: 13.0,
        root_r: Some(root_r),
    }
    .to_section(SectionId(0), "圧延H形鋼".into())
}

#[test]
fn issue_1912_gates_both_full_section_ratios_on_the_compressed_web() {
    let model = issue_model();
    let section = rolled_h(200.0, 2.0, 0.0);
    for sign in [1.0, -1.0] {
        let forces = with_forces(
            &issue_forces(),
            issue_forces().position(),
            [(5, sign * 100e6), (2, 0.0)],
        );
        let outcome = check(
            &model,
            &section,
            &forces,
            LoadTerm::Short,
            MemberKind::Column,
        );
        assert!(matches!(outcome, CheckOutcome::Skipped { reason }
            if reason.contains("局部座屈") && reason.contains("ウェブ d/t=187.0000（上限 47.2567）")));

        let control = check(
            &model,
            &model.sections[0],
            &forces,
            LoadTerm::Short,
            MemberKind::Column,
        );
        let CheckOutcome::Checked(result) = control else {
            panic!("{control:?}");
        };
        assert!(result.ok(), "{result:?}");
        // A=8192 mm²、Z=1148243.413333333 mm³、短期 ft=235、fb=192.3917841968 N/mm²。
        let axial_bending = &result.components[0];
        assert_eq!(axial_bending.kind, CheckKind::AxialBending);
        assert!(
            (axial_bending.ratio - 0.410_591_328_440_000_8).abs() < 1e-12,
            "{result:?}"
        );
        assert!(axial_bending.detail.contains("式(6.3) 引張側=0.4106"));
        assert!(axial_bending.detail.contains("式(6.4) 曲げ圧縮側=0.4038"));
    }
}

#[test]
fn a_slender_plate_is_checked_only_if_it_has_compression() {
    let model = issue_model();
    let web_slender = rolled_h(200.0, 2.0, 0.0);
    let flange_slender = rolled_h(500.0, 10.0, 0.0);

    // 曲げ勾配 1/8 N/mm³ に対し、ウェブ端 y=187 mm とフランジ端 y=200 mm が応力度ゼロの境界。
    for (section, boundary_stress_mpa, compressed_plate) in [
        (&web_slender, 23.375, "ウェブ d/t=187.0000"),
        (&flange_slender, 25.0, "下フランジ b/t=19.2308"),
    ] {
        for (offset_mpa, has_compression) in [(-0.125, true), (0.0, false), (0.125, false)] {
            let forces = with_forces(
                &issue_forces(),
                issue_forces().position(),
                [
                    (0, section.area * (boundary_stress_mpa + offset_mpa)),
                    (5, -section.iy / 8.0),
                    (2, 0.0),
                ],
            );
            let outcome = check(
                &model,
                section,
                &forces,
                LoadTerm::Short,
                MemberKind::Column,
            );
            if has_compression {
                assert!(matches!(outcome, CheckOutcome::Skipped { reason }
                    if reason.contains(compressed_plate)));
            } else {
                assert!(matches!(outcome, CheckOutcome::Checked(result) if result.ok()));
            }
        }
    }
}

#[test]
fn fillet_radius_changes_the_web_width_used_in_design() {
    let model = issue_model();
    let rolled = rolled_h(200.0, 7.5, 16.0);
    let built = SectionShape::SteelH {
        height: 400.0,
        width: 200.0,
        flange_thick: 13.0,
        web_thick: 7.5,
        root_r: Some(0.0),
    }
    .to_section(SectionId(0), "溶接組立H形鋼".into());
    let forces = with_forces(
        &issue_forces(),
        issue_forces().position(),
        [(5, 100e6), (2, 0.0)],
    );
    // 圧延材はフィレット先端間342 mm、溶接組立材は内法374 mm。
    let rolled_result = check(
        &model,
        &rolled,
        &forces,
        LoadTerm::Short,
        MemberKind::Column,
    );
    assert!(matches!(rolled_result, CheckOutcome::Checked(result) if result.ok()));
    let built_result = check(&model, &built, &forces, LoadTerm::Short, MemberKind::Column);
    assert!(matches!(built_result, CheckOutcome::Skipped { reason }
        if reason.contains("ウェブ d/t=49.8667（上限 47.2567）")));
}

#[test]
fn a_rolled_section_with_supplied_properties_can_use_the_web_clear_depth() {
    let model = issue_model();
    let mut section = rolled_h(200.0, 7.5, 16.0);
    section.property_basis.area = PropertyBasis::Supplied;
    section.property_basis.iy = PropertyBasis::Supplied;
    section.property_basis.iz = PropertyBasis::Supplied;
    section.property_basis.j = PropertyBasis::Supplied;
    let SectionShape::SteelH { root_r, .. } = section.shape.as_mut().unwrap() else {
        unreachable!()
    };
    *root_r = None;
    let forces = with_forces(
        &issue_forces(),
        issue_forces().position(),
        [(5, 100e6), (2, 0.0)],
    );
    let outcome = check(
        &model,
        &section,
        &forces,
        LoadTerm::Short,
        MemberKind::Column,
    );
    assert!(matches!(outcome, CheckOutcome::Skipped { reason }
        if reason.contains("ウェブ d/t=49.8667（上限 47.2567）")));

    let mut section = model.sections[0].clone();
    section.property_basis.area = PropertyBasis::Supplied;
    section.property_basis.iy = PropertyBasis::Supplied;
    section.property_basis.iz = PropertyBasis::Supplied;
    section.property_basis.j = PropertyBasis::Supplied;
    let SectionShape::SteelH { root_r, .. } = section.shape.as_mut().unwrap() else {
        unreachable!()
    };
    *root_r = None;
    let outcome = check(
        &model,
        &section,
        &forces,
        LoadTerm::Short,
        MemberKind::Column,
    );
    assert!(matches!(outcome, CheckOutcome::Checked(result) if result.ok()));
    for (area, iy) in [
        (PropertyBasis::Shape, PropertyBasis::Supplied),
        (PropertyBasis::Supplied, PropertyBasis::Shape),
    ] {
        section.property_basis.area = area;
        section.property_basis.iy = iy;
        let outcome = check(
            &model,
            &section,
            &forces,
            LoadTerm::Short,
            MemberKind::Column,
        );
        assert!(matches!(outcome, CheckOutcome::Checked(result) if result.ok()));
    }
    section.property_basis.iy = PropertyBasis::PendingShape;
    assert!(
        matches!(check(&model, &section, &forces, LoadTerm::Short, MemberKind::Column),
        CheckOutcome::Skipped { reason } if reason.contains("全断面性能を確定できません"))
    );
}

#[test]
fn inconsistent_shape_derived_properties_cannot_establish_plate_compression() {
    let model = issue_model();
    let section = rolled_h(200.0, 8.0, 16.0);
    let forces = with_forces(
        &issue_forces(),
        issue_forces().position(),
        [(5, 100e6), (2, 0.0)],
    );
    for (area_factor, iy_factor) in [(1.01, 1.0), (1.0, 1.01)] {
        let mut section = section.clone();
        section.area *= area_factor;
        section.iy *= iy_factor;
        let outcome = check(
            &model,
            &section,
            &forces,
            LoadTerm::Short,
            MemberKind::Column,
        );
        assert!(matches!(outcome, CheckOutcome::Skipped { reason }
            if reason.contains("全断面性能を確定できません") && reason.contains("一致しません")));
    }
}

#[test]
fn slenderness_uses_each_plates_actual_thickness_to_select_f() {
    let mut model = issue_model();
    model.materials[0].name = "SN400B".into();
    let section = SectionShape::SteelH {
        height: 870.0,
        width: 1440.0,
        flange_thick: 45.0,
        web_thick: 16.0,
        root_r: Some(0.0),
    }
    .to_section(SectionId(0), "溶接組立H形鋼".into());
    let forces = with_forces(
        &issue_forces(),
        issue_forces().position(),
        [(5, 100e6), (2, 0.0)],
    );
    let outcome = check(
        &model,
        &section,
        &forces,
        LoadTerm::Short,
        MemberKind::Column,
    );
    // 16 mm の F=235 では d/t=48.75 が超過。45 mm の F=215 では b/t=16 が上限内。
    assert!(matches!(outcome, CheckOutcome::Skipped { reason }
        if reason.contains("ウェブ d/t=48.7500（上限 47.2567）") && !reason.contains("フランジ")));
}

#[test]
fn slender_plates_leave_independent_failures_and_unavailability_visible() {
    let model = issue_model();
    let section = rolled_h(200.0, 2.0, 0.0);
    let forces = with_forces(
        &issue_forces(),
        issue_forces().position(),
        [(0, 1_500_000.0), (5, 400e6), (1, 200_000.0), (2, 0.0)],
    );
    let mut ctx = column_context(&model, LoadTerm::Short);
    ctx.column_lateral_buckling_length = Some(Err("実材端の横座屈支点が未確認です"));
    let outcomes: Vec<_> = SteelDesign
        .check_outcomes(&forces, &section, &model.materials[0], &ctx)
        .collect();
    assert!(
        matches!(outcomes.as_slice(), [CheckOutcome::Checked(result), CheckOutcome::Skipped { reason }]
        if !result.ok()
            && result.components.iter().map(|c| c.kind).eq([CheckKind::Axial, CheckKind::Shear])
            && reason.contains("局部座屈")
            && reason.contains("横座屈支点が未確認"))
    );
}

#[test]
fn a_supplied_full_section_area_retains_the_independent_axial_failure() {
    let model = issue_model();
    let mut section = rolled_h(200.0, 2.0, 0.0);
    section.property_basis.area = PropertyBasis::Supplied;
    section.area = 5950.0;
    let forces = with_forces(
        &issue_forces(),
        issue_forces().position(),
        [(0, 1_500_000.0), (5, 400e6), (2, 0.0)],
    );
    let ctx = column_context(&model, LoadTerm::Short);
    let outcomes: Vec<_> = SteelDesign
        .check_outcomes(&forces, &section, &model.materials[0], &ctx)
        .collect();
    assert!(
        matches!(outcomes.as_slice(), [CheckOutcome::Checked(result), CheckOutcome::Skipped { reason }]
        if matches!(&result.components[..], [axial]
                if axial.kind == CheckKind::Axial && (axial.ratio - 1.072_769_533_345_253_2).abs() < 1e-12)
            && reason.contains("局部座屈"))
    );
}

#[test]
fn issue_1931_applies_the_web_limit_for_each_loading() {
    let model = issue_model();
    let slender = rolled_h(200.0, 2.0, 0.0);
    let intermediate = rolled_h(200.0, 6.0, 0.0);
    let compact = &model.sections[0];
    // 短期、d=374 mm、F=235、E=205000。中間断面の d/t は62.3333で、軸力によって緩和の成否が分かれる。
    for (section, n, mz, rejected_by, effective_area) in [
        (&slender, 0.0, 100e6, Some("上限 70.8850"), None),
        (&slender, 0.0, 1_000e6, Some("上限 70.8850"), None),
        (&intermediate, 0.0, -100e6, None, None),
        (&intermediate, -77_000.0, 0.0, Some("上限 47.2567"), None),
        (compact, -77_000.0, 0.0, None, None),
        (&intermediate, -77_000.0, 100e6, None, None),
        (&intermediate, -190_850.0, 100e6, None, None),
        (&intermediate, -190_864.0, 100e6, None, Some("7443.9884")),
        (&intermediate, -300_000.0, 100e6, None, Some("7267.9478")),
        (&intermediate, -600_000.0, 100e6, None, Some("6901.2396")),
        (compact, -800_000.0, 20e6, None, None),
    ] {
        let forces = with_forces(
            &issue_forces(),
            issue_forces().position(),
            [(0, n), (5, mz), (2, 0.0)],
        );
        let outcome = check(
            &model,
            section,
            &forces,
            LoadTerm::Short,
            MemberKind::Column,
        );
        if let Some(limit) = rejected_by {
            assert!(
                matches!(&outcome, CheckOutcome::Skipped { reason }
                if reason.contains("ウェブ d/t") && reason.contains(limit)),
                "{outcome:?}"
            );
        } else {
            assert!(
                matches!(&outcome, CheckOutcome::Checked(result)
                if result.components[0].kind == CheckKind::AxialBending
                    && match effective_area {
                        Some(area) => result.components[0].detail.contains(&format!("有効断面 A={area} mm²")),
                        None => result.ok() && !result.components[0].detail.contains("有効断面"),
                    }),
                "{outcome:?}"
            );
        }
    }
}

#[test]
fn issue_1931_checks_the_flange_that_can_be_in_compression() {
    let model = issue_model();
    let section = rolled_h(500.0, 8.0, 0.0);
    for (n, mz, flange) in [
        (0.0, 100e6, "上フランジ"),
        (0.0, -100e6, "下フランジ"),
        (-77_000.0, 0.0, "上下フランジ"),
    ] {
        let forces = with_forces(
            &issue_forces(),
            issue_forces().position(),
            [(0, n), (5, mz), (2, 0.0)],
        );
        let outcome = check(
            &model,
            &section,
            &forces,
            LoadTerm::Short,
            MemberKind::Column,
        );
        assert!(
            matches!(&outcome, CheckOutcome::Skipped { reason }
            if reason.contains(&format!("{flange} b/t=19.2308（上限 15.6538）"))
                && !reason.contains("ウェブ d/t")),
            "{outcome:?}"
        );
    }
    for (mz, centroid) in [(100e6, "図心 y=-15.8254"), (-100e6, "図心 y=15.8254")] {
        let forces = with_forces(
            &issue_forces(),
            issue_forces().position(),
            [(0, -77_000.0), (5, mz), (2, 0.0)],
        );
        let outcome = check(
            &model,
            &section,
            &forces,
            LoadTerm::Short,
            MemberKind::Column,
        );
        assert!(
            matches!(&outcome, CheckOutcome::Checked(result) if result.components.iter().any(|c|
            c.kind == CheckKind::AxialBending && c.detail.contains("有効断面 A=14782.9733 mm²") && c.detail.contains(centroid))),
            "{outcome:?}"
        );
    }
}

#[test]
fn omitted_radius_uses_the_same_compression_limit_as_explicit_zero() {
    let model = issue_model();
    let with_fillet = rolled_h(200.0, 6.0, 16.0);
    let mut unknown = with_fillet.clone();
    unknown.property_basis.area = PropertyBasis::Supplied;
    unknown.property_basis.iy = PropertyBasis::Supplied;
    unknown.property_basis.iz = PropertyBasis::Supplied;
    unknown.property_basis.j = PropertyBasis::Supplied;
    let SectionShape::SteelH { root_r, .. } = unknown.shape.as_mut().unwrap() else {
        unreachable!()
    };
    *root_r = None;
    let forces = with_forces(
        &issue_forces(),
        issue_forces().position(),
        [(0, -77_000.0), (5, 100e6), (2, 0.0)],
    );
    let known = check(
        &model,
        &with_fillet,
        &forces,
        LoadTerm::Short,
        MemberKind::Column,
    );
    assert!(matches!(known, CheckOutcome::Checked(result) if result.ok()));
    let omitted = check(
        &model,
        &unknown,
        &forces,
        LoadTerm::Short,
        MemberKind::Column,
    );
    let explicit = unknown.with_surface_radius(Some(0.0)).unwrap();
    assert_eq!(
        omitted,
        check(
            &model,
            &explicit,
            &forces,
            LoadTerm::Short,
            MemberKind::Column
        )
    );
    assert!(matches!(omitted, CheckOutcome::Checked(result) if result.ok()));
    let pure_bending = check(
        &model,
        &unknown,
        &with_forces(&forces, forces.position(), [(0, 0.0)]),
        LoadTerm::Short,
        MemberKind::Column,
    );
    assert!(matches!(pure_bending, CheckOutcome::Checked(result) if result.ok()));
}

#[test]
fn issue_1931_preserves_independent_compression_and_web_shear_failures() {
    let model = issue_model();
    let section = rolled_h(200.0, 2.0, 0.0);
    let mut ctx = column_context(&model, LoadTerm::Short);
    ctx.lk_z = Some(7_000.0);
    for mz in [0.0, 100e6] {
        // N/A=134.5 N/mm² は短期材料許容上限235以下だが、弱軸座屈を考慮したfcを超える。
        let forces = with_forces(
            &issue_forces(),
            issue_forces().position(),
            [(0, -800_000.0), (5, mz), (1, 200_000.0), (2, 0.0)],
        );
        let outcomes: Vec<_> = SteelDesign
            .check_outcomes(&forces, &section, &model.materials[0], &ctx)
            .collect();
        assert!(
            matches!(outcomes.as_slice(), [CheckOutcome::Checked(result), CheckOutcome::Skipped { reason }]
            if !result.ok()
                && result.components.iter().any(|c| c.kind == CheckKind::Axial && c.ratio > 1.0 && c.detail.contains("fc="))
                && result.components.iter().any(|c| c.kind == CheckKind::Shear && c.ratio > 1.0
                    && c.detail.contains("材料許容上限"))
                && (mz == 0.0 || result.components.iter().any(|c| c.kind == CheckKind::AxialBending
                    && c.detail.contains("有効断面")))
                && reason.contains("局部座屈")),
            "{outcomes:?}"
        );
    }
}

#[test]
fn issue_1931_keeps_the_statutory_slenderness_failure() {
    let model = issue_model();
    let section = rolled_h(200.0, 2.0, 0.0);
    let mut ctx = column_context(&model, LoadTerm::Short);
    ctx.lk_z = Some(20_000.0);
    let forces = with_forces(
        &issue_forces(),
        issue_forces().position(),
        [(0, -77_000.0), (5, 100e6), (2, 0.0)],
    );
    let outcomes: Vec<_> = SteelDesign
        .check_outcomes(&forces, &section, &model.materials[0], &ctx)
        .collect();
    assert!(
        matches!(outcomes.as_slice(), [CheckOutcome::Checked(result), CheckOutcome::Skipped { reason }]
        if matches!(&result.components[..], [provision] if provision.kind == CheckKind::Provision && provision.ratio > 1.0)
            && reason.contains("局部座屈")),
        "{outcomes:?}"
    );
}

#[test]
fn issue_1931_keeps_an_independent_material_failure_if_buckling_length_is_unknown() {
    let model = issue_model();
    let section = rolled_h(200.0, 2.0, 0.0);
    let mut ctx = column_context(&model, LoadTerm::Short);
    ctx.lk_z = Some(f64::NAN);
    let forces = with_forces(
        &issue_forces(),
        issue_forces().position(),
        [(0, -1_500_000.0), (5, 100e6), (2, 0.0)],
    );
    let outcomes: Vec<_> = SteelDesign
        .check_outcomes(&forces, &section, &model.materials[0], &ctx)
        .collect();
    assert!(
        matches!(outcomes.as_slice(), [CheckOutcome::Checked(result), CheckOutcome::Skipped { reason }]
        if matches!(&result.components[..], [axial] if axial.kind == CheckKind::Axial && axial.detail.contains("材料許容上限="))
            && reason.contains("座屈長さ") && reason.contains("局部座屈")),
        "{outcomes:?}"
    );
}

fn weak_bending_only() -> MemberForcesAt {
    with_forces(
        &issue_forces(),
        issue_forces().position(),
        [(0, 0.0), (2, 0.0), (4, 2e6), (5, 0.0)],
    )
}

fn symmetric_h(width: f64, tw: f64, tf: f64, omit_radius: bool) -> Section {
    SectionShape::SteelH {
        height: 400.0,
        width,
        flange_thick: tf,
        web_thick: tw,
        root_r: (!omit_radius).then_some(0.0),
    }
    .to_section(SectionId(0), "上下対称H形鋼".into())
}

fn weak_bending_check(model: &Model, section: &Section, forces: &MemberForcesAt) -> CheckOutcome {
    check(model, section, forces, LoadTerm::Short, MemberKind::Column)
}

#[test]
fn issue_1943_pure_weak_bending_checks_only_the_compressed_flange_outstands() {
    let model = issue_model();
    for built in [false, true] {
        for (my, compressed, tension) in [(2e6, "−", "＋"), (-2e6, "＋", "−")] {
            let forces = with_forces(
                &weak_bending_only(),
                weak_bending_only().position(),
                [(4, my)],
            );
            let thin = symmetric_h(200.0, 8.0, 4.0, built);
            let outcome = weak_bending_check(&model, &thin, &forces);
            assert!(
                matches!(&outcome, CheckOutcome::Skipped { reason }
                    if reason.contains(&format!("上フランジ（局所z{compressed}側） b/t=25.0000（上限 15.6538）"))
                    && reason.contains(&format!("下フランジ（局所z{compressed}側） b/t=25.0000（上限 15.6538）"))
                    && !reason.contains(&format!("局所z{tension}側"))
                    && !reason.contains("ウェブ d/t")),
                "{outcome:?}"
            );

            let thick_flange = symmetric_h(200.0, 8.0, 7.0, built);
            let control = weak_bending_check(&model, &thick_flange, &forces);
            let CheckOutcome::Checked(result) = control else {
                panic!("{control:?}");
            };
            let component = &result.components[0];
            // Iz=9,349,802.6667 mm⁴、全幅200 mm、My=2 kN·m、短期許容235 N/mm²。
            assert_eq!(component.kind, CheckKind::AxialBending);
            assert!((component.ratio - 0.091_024_790_589_580_43).abs() < 1e-12);
            assert!(result.ok(), "{result:?}");
        }
    }
}

#[test]
fn batch_effective_section_requires_matching_full_section_properties() {
    use sepika_element::frame::beam::MemberForces;
    let mut model = input::cantilever(-420_000.0, 10e6, 0.0);
    let elem = model.elements[0].id;
    let mut section = symmetric_h(260.0, 10.0, 6.0, false);
    section.material = model.sections[0].material;
    section.frame_use = model.sections[0].frame_use;
    model.sections[0] = section.clone();
    model
        .steel_design_attrs
        .push(sepika_core::model::SteelDesignAttr {
            elem,
            lb_direct: None,
            lateral_brace_count: None,
            lk_y_direct: Some(6000.0),
            lk_z_direct: Some(6000.0),
            shear_areas_mm2: [None; 2],
            column_lateral_buckling_end_supports: None,
        });
    let check = |model: &Model, axial_n| {
        let loads = [(model.load_cases[0].id, 1.0)];
        let forces = MemberForces {
            at: [0.0, 0.5, 1.0]
                .map(|pos| (pos, [axial_n, 0.0, 0.0, 0.0, 0.0, 10e6]))
                .to_vec(),
        };
        sepika_design_jp::run_member_design_checks(
            model,
            &[(elem, forces)],
            &[],
            &sepika_design_jp::MemberDesignCheckOptions {
                term: LoadTerm::Long,
                load: MemberLoadSource::Selected(&loads),
                ..Default::default()
            },
        )
        .unwrap()
        .member_checks
    };

    for property_basis in [PropertyBasis::Shape, PropertyBasis::Supplied] {
        let control = &mut model.sections[0];
        control.property_basis.area = property_basis;
        control.property_basis.iy = property_basis;
        control.property_basis.iz = property_basis;
        control.iy = f64::from_bits(section.iy.to_bits() + 1);
        let outcomes = check(&model, -420_000.0);
        assert!(
            outcomes.iter().any(
                |(_, _, outcome)| matches!(outcome, CheckOutcome::Checked(result)
            if result.components.iter().any(|c| c.kind == CheckKind::AxialBending && c.ratio > 1.1
                && c.detail.contains("有効断面")))
            ),
            "{outcomes:?}"
        );
    }

    let before_shape_update = symmetric_h(260.0, 760.0 / 376.0, 12.0, false);
    let supplied_basis = model.sections[0].property_basis;
    for (basis, area, iy, iz, expected_reason) in [
        (
            section.property_basis,
            section.area,
            section.iy,
            before_shape_update.iz,
            "弱軸断面二次モーメントの記録値",
        ),
        (
            supplied_basis,
            section.area,
            section.iy,
            before_shape_update.iz,
            "弱軸断面二次モーメントの記録値",
        ),
        (
            supplied_basis,
            section.area,
            section.iy,
            1e6,
            "弱軸断面二次モーメントの記録値",
        ),
        (
            supplied_basis,
            section.area,
            section.iy * 2.0,
            section.iz,
            "強軸断面二次モーメントの記録値",
        ),
        (
            supplied_basis,
            1000.0,
            section.iy,
            section.iz,
            "全断面積の供給値",
        ),
    ] {
        model.sections[0].property_basis = basis;
        model.sections[0].area = area;
        model.sections[0].iy = iy;
        model.sections[0].iz = iz;
        let outcomes = check(&model, -420_000.0);
        assert!(
            outcomes.iter().any(
                |(_, _, outcome)| matches!(outcome, CheckOutcome::Skipped { reason }
            if reason.contains(expected_reason) && reason.contains("現在の断面形状と一致しません"))
            ),
            "{outcomes:?}"
        );
        assert!(
            outcomes
                .iter()
                .all(|(_, _, outcome)| !matches!(outcome, CheckOutcome::Checked(_))),
            "{outcomes:?}"
        );
    }

    model.sections[0].area = section.area;
    model.sections[0].iz = before_shape_update.iz;
    model.load_cases[0].nodal[0].values[2] = -1_200_000.0;
    let outcomes = check(&model, -1_200_000.0);
    assert!(
        outcomes.iter().any(
            |(_, _, outcome)| matches!(outcome, CheckOutcome::Checked(result)
        if result.components.iter().any(|c| c.kind == CheckKind::Axial && c.ratio > 1.0))
        ),
        "{outcomes:?}"
    );
}

#[test]
fn issue_1943_batch_check_does_not_report_a_full_section_pass_above_the_flange_limit() {
    use sepika_element::frame::beam::MemberForces;
    let mut model = issue_model();
    let elem = model.elements[0].id;
    for (tf, within_limit) in [(4.0, false), (7.0, true)] {
        let mut section = symmetric_h(200.0, 8.0, tf, false);
        section.material = model.sections[0].material;
        section.frame_use = model.sections[0].frame_use;
        model.sections[0] = section;
        let forces = MemberForces {
            at: [0.0, 0.5, 1.0]
                .map(|pos| (pos, [0.0, 0.0, 0.0, 0.0, 2e6, 0.0]))
                .to_vec(),
        };
        let report = sepika_design_jp::run_member_design_checks(
            &model,
            &[(elem, forces)],
            &[],
            &sepika_design_jp::MemberDesignCheckOptions {
                term: LoadTerm::Short,
                ..Default::default()
            },
        )
        .unwrap();
        assert_eq!(report.member_checks.len(), 3);
        for (_, _, outcome) in report.member_checks {
            if within_limit {
                assert!(
                    matches!(&outcome, CheckOutcome::Checked(result)
                    if result.ok() && (result.ratio() - 0.091_024_790_589_580_43).abs() < 1e-12),
                    "{outcome:?}"
                );
            } else {
                assert!(
                    matches!(&outcome, CheckOutcome::Skipped { reason }
                    if reason.contains("b/t=25.0000") && !reason.contains("ウェブ d/t")),
                    "{outcome:?}"
                );
            }
        }
    }
}

#[test]
fn issue_1943_includes_the_flange_width_to_thickness_limit() {
    let model = issue_model();
    // tf=8 mm に対して幅250.4602741677215 mmで b/t=15.653767135482594。
    for (width, within_limit) in [(250.460_274_167_721_5, true), (250.461, false)] {
        let section = symmetric_h(width, 8.0, 8.0, false);
        let outcome = weak_bending_check(&model, &section, &weak_bending_only());
        if within_limit {
            assert!(matches!(outcome, CheckOutcome::Checked(result) if result.ok()));
        } else {
            assert!(
                matches!(outcome, CheckOutcome::Skipped { reason } if reason.contains("b/t=15.6538"))
            );
        }
    }
}

#[test]
fn issue_1943_keeps_weak_and_nonfinite_shear_reasons_at_an_early_exit() {
    let model = issue_model();
    let section = symmetric_h(200.0, 8.0, 4.0, false);
    for (qy, qz, weak_unconfirmed, nonfinite) in [
        (0.0, 1_000.0, true, false),
        (f64::NAN, 1_000.0, true, true),
        (0.0, f64::INFINITY, false, true),
    ] {
        let forces = with_forces(
            &weak_bending_only(),
            weak_bending_only().position(),
            [(1, qy), (2, qz)],
        );
        let outcome = weak_bending_check(&model, &section, &forces);
        assert!(
            matches!(&outcome, CheckOutcome::Skipped { reason }
                if reason.contains("局部座屈")
                && reason.contains("弱軸せん断力Qzの照査条件を確定できません") == weak_unconfirmed
                && reason.contains("せん断力が欠落しています") == nonfinite),
            "{outcome:?}"
        );
    }
    let biaxial = weak_bending_check(
        &model,
        &section,
        &with_forces(
            &weak_bending_only(),
            weak_bending_only().position(),
            [(5, 1e6), (2, f64::NAN)],
        ),
    );
    assert!(
        matches!(&biaxial, CheckOutcome::Skipped { reason }
        if reason.contains("局部座屈") && reason.contains("せん断力が欠落しています")
        && !reason.contains("同時に作用")),
        "{biaxial:?}"
    );
    let mut compact = symmetric_h(200.0, 9.0, 7.0, false);
    compact.iy *= 2.0;
    let outcome = weak_bending_check(
        &model,
        &compact,
        &with_forces(
            &weak_bending_only(),
            weak_bending_only().position(),
            [(0, -1_000.0), (2, 1_000.0)],
        ),
    );
    assert!(
        matches!(&outcome, CheckOutcome::Skipped { reason }
            if reason.contains("強軸断面二次モーメント")
            && !reason.contains("局部座屈")
            && reason.contains("弱軸せん断力Qzの照査条件を確定できません")),
        "{outcome:?}"
    );
}

#[test]
fn issue_1943_biaxial_flange_compression_uses_both_signs_and_the_plate_midplane() {
    let model = issue_model();
    let section = symmetric_h(200.0, 12.0, 4.0, false);
    // A=6304 mm²、Iz=5,389,781.3333 mm⁴、Iy=122,964,821.3333 mm⁴。
    // N/A=24.875 MPaで、強軸・弱軸がともに圧縮となる側のフランジ中心面自由縁の応力度はゼロ。
    for (mz, upper_lower) in [
        (7_685_301.333_333_333, "上"),
        (-7_685_301.333_333_333, "下"),
    ] {
        for (my, side) in [(673_722.666_666_666_6, "−"), (-673_722.666_666_666_6, "＋")] {
            for (n, compressed) in [(156_024.0, true), (156_812.0, false), (157_600.0, false)] {
                let forces = with_forces(
                    &weak_bending_only(),
                    weak_bending_only().position(),
                    [(0, n), (4, my), (5, mz)],
                );
                let outcome = weak_bending_check(&model, &section, &forces);
                if compressed {
                    let CheckOutcome::Skipped { reason } = outcome else {
                        panic!("{outcome:?}");
                    };
                    assert!(
                        reason.contains(&format!(
                            "{upper_lower}フランジ（局所z{side}側） b/t=25.0000"
                        )),
                        "{reason}"
                    );
                    assert_eq!(reason.matches(" b/t=").count(), 1, "{reason}");
                    assert!(!reason.contains("ウェブ d/t"), "{reason}");
                } else {
                    assert!(
                        matches!(&outcome, CheckOutcome::Checked(result) if result.ok()),
                        "{outcome:?}"
                    );
                }
            }
        }
    }
    // 強軸曲げで圧縮となる上フランジは支持側が圧縮なので、片方の自由縁が引張でも両突出部が対象。
    let forces = with_forces(
        &weak_bending_only(),
        weak_bending_only().position(),
        [(4, 673_722.666_666_666_6), (5, 7_685_301.333_333_333)],
    );
    let outcome = weak_bending_check(&model, &section, &forces);
    assert!(
        matches!(&outcome, CheckOutcome::Skipped { reason }
            if reason.contains("上フランジ（局所z＋側） b/t=25.0000")
            && reason.contains("上フランジ（局所z−側） b/t=25.0000")
            && reason.contains("下フランジ（局所z−側） b/t=25.0000")
            && !reason.contains("下フランジ（局所z＋側）")),
        "{outcome:?}"
    );
}

#[test]
fn issue_1943_web_limit_depends_on_in_plane_axial_force_and_strong_bending() {
    let model = issue_model();
    for built in [false, true] {
        let section = symmetric_h(200.0, 8.0, 7.0, built);
        // A=5888 mm²、平板端 y=193 mm。Mz/Iy=1/16 N/mm³ では N=71.024 kN でウェブ端が応力度ゼロ。
        for (n, mz, compressed) in [
            (1_000.0, 0.0, false),
            (-1_000.0, 0.0, true),
            (0.0, 9_154_210.666_666_666, true),
            (70_656.0, 9_154_210.666_666_666, true),
            (71_024.0, -9_154_210.666_666_666, false),
        ] {
            let forces = with_forces(
                &weak_bending_only(),
                weak_bending_only().position(),
                [(0, n), (5, mz)],
            );
            let outcome = weak_bending_check(&model, &section, &forces);
            if compressed {
                assert!(
                    matches!(&outcome, CheckOutcome::Skipped { reason }
                        if reason.contains("ウェブ d/t=48.2500（上限 47.2567）")
                        && !reason.contains("フランジ")),
                    "{outcome:?}"
                );
            } else {
                assert!(
                    matches!(&outcome, CheckOutcome::Checked(result) if result.ok()),
                    "{outcome:?}"
                );
            }
        }
        let thicker_web = symmetric_h(200.0, 9.0, 7.0, built);
        let forces = with_forces(
            &weak_bending_only(),
            weak_bending_only().position(),
            [(5, 9_154_210.666_666_666)],
        );
        let outcome = weak_bending_check(&model, &thicker_web, &forces);
        assert!(
            matches!(&outcome, CheckOutcome::Checked(result) if result.ok()),
            "{outcome:?}"
        );
    }
}

#[test]
fn issue_1943_unconfirmed_compression_cannot_use_full_section_bending() {
    let model = issue_model();
    let section = symmetric_h(200.0, 8.0, 7.0, false);
    for (section, my, reason_text) in [
        (
            Section {
                iz: section.iz * 2.0,
                ..section.clone()
            },
            2e6,
            "弱軸断面二次モーメントの記録値",
        ),
        (
            Section {
                width: 150.0,
                ..section.clone()
            },
            2e6,
            "全断面性能を確定できません",
        ),
        (section, f64::NAN, "曲げMy・Mzが欠落しています"),
    ] {
        let forces = with_forces(
            &weak_bending_only(),
            weak_bending_only().position(),
            [(4, my)],
        );
        let outcome = weak_bending_check(&model, &section, &forces);
        assert!(
            matches!(&outcome, CheckOutcome::Skipped { reason } if reason.contains(reason_text)),
            "{outcome:?}"
        );
    }
}

#[test]
fn issue_1943_unchecked_axial_bending_retains_independent_failures() {
    let model = issue_model();
    let section = symmetric_h(200.0, 8.0, 4.0, false);
    let mut ctx = column_context(&model, LoadTerm::Short);
    ctx.column_lateral_buckling_length = Some(Err("実材端支持が未確認です"));
    for (n, lk_z, expected) in [
        (-2e6, 3000.0, CheckKind::Axial),
        (2e6, 3000.0, CheckKind::Axial),
        (-1000.0, 20_000.0, CheckKind::Provision),
    ] {
        ctx.lk_z = Some(lk_z);
        let forces = with_forces(
            &weak_bending_only(),
            weak_bending_only().position(),
            [(0, n), (4, 45e6), (5, 1e6), (1, 500_000.0)],
        );
        let outcomes: Vec<_> = SteelDesign
            .check_outcomes(&forces, &section, &model.materials[0], &ctx)
            .collect();
        let [CheckOutcome::Checked(result), CheckOutcome::Skipped { reason }] = outcomes.as_slice()
        else {
            panic!("{outcomes:?}");
        };
        assert_eq!(
            result
                .components
                .iter()
                .map(|component| component.kind)
                .collect::<Vec<_>>(),
            [expected, CheckKind::Shear]
        );
        assert!(result.components[0].ratio > 1.0);
        assert!((result.components[1].ratio - 1.175_132_169_703_157_1).abs() < 1e-12);
        assert!(
            reason.contains("局部座屈") && reason.contains("実材端支持が未確認です"),
            "{reason}"
        );
    }
}

#[test]
fn issue_1943_unconfirmed_section_properties_cannot_establish_compression_or_slenderness_failure() {
    let model = issue_model();
    let section = symmetric_h(200.0, 8.0, 7.0, false);
    let ctx = column_context(&model, LoadTerm::Short);
    let forces = with_forces(
        &weak_bending_only(),
        weak_bending_only().position(),
        [(0, -500_000.0)],
    );
    let check = |section: &Section| {
        SteelDesign
            .check_outcomes(&forces, section, &model.materials[0], &ctx)
            .collect::<Vec<_>>()
    };
    let baseline = check(&section);
    assert!(matches!(
        baseline.as_slice(),
        [CheckOutcome::Skipped { reason }] if reason.contains("ウェブ d/t=48.2500")
    ));

    // 正しい λ=75.284、軸力比0.504。Izを1/4にすると見かけの軸力比1.374、1/16では見かけのλ=301.137。
    for (section, property) in [
        (
            Section {
                iz: section.iz / 4.0,
                ..section.clone()
            },
            "弱軸断面二次モーメント",
        ),
        (
            Section {
                iz: section.iz / 16.0,
                ..section.clone()
            },
            "弱軸断面二次モーメント",
        ),
        (
            Section {
                iy: section.iy / 16.0,
                ..section.clone()
            },
            "強軸断面二次モーメント",
        ),
        (
            Section {
                area: section.area / 4.0,
                ..section
            },
            "全断面積",
        ),
    ] {
        let outcomes = check(&section);
        assert!(
            matches!(outcomes.as_slice(), [CheckOutcome::Skipped { reason }]
                if reason.contains("有効細長比と許容圧縮応力度に必要なH形断面性能")
                && reason.contains(property)),
            "{outcomes:?}"
        );
    }
}

#[test]
fn issue_1943_unconfirmed_inertia_preserves_only_independent_material_and_web_shear_failures() {
    let model = issue_model();
    let mut section = symmetric_h(200.0, 8.0, 7.0, false);
    section.iy /= 16.0;
    section.iz /= 16.0;
    let forces = with_forces(
        &weak_bending_only(),
        weak_bending_only().position(),
        [(0, -1_600_000.0), (1, 500_000.0)],
    );
    let outcomes = SteelDesign
        .check_outcomes(
            &forces,
            &section,
            &model.materials[0],
            &column_context(&model, LoadTerm::Short),
        )
        .collect::<Vec<_>>();
    let [CheckOutcome::Checked(result), CheckOutcome::Skipped { reason }] = outcomes.as_slice()
    else {
        panic!("{outcomes:?}");
    };
    // 全断面積5,888 mm²、ウェブ内法386 mm、短期許容圧縮の材料上限235・許容せん断235/√3 N/mm²。
    let [axial, shear] = result.components.as_slice() else {
        panic!("{result:?}");
    };
    assert_eq!(axial.kind, CheckKind::Axial);
    assert!(
        (axial.ratio - 1.156_336_725_254_394).abs() < 1e-12,
        "{axial:?}"
    );
    assert!(axial.detail.contains("材料許容上限"));
    assert_eq!(shear.kind, CheckKind::Shear);
    assert!(
        (shear.ratio - 1.193_398_472_859_164_7).abs() < 1e-12,
        "{shear:?}"
    );
    assert!(
        reason.contains("有効細長比") && reason.contains("弱軸断面二次モーメント"),
        "{reason}"
    );
}

#[test]
fn issue_1943_partial_slenderness_can_prove_a_statutory_limit_or_axial_failure() {
    let model = issue_model();
    let section = symmetric_h(200.0, 8.0, 7.0, false);
    let unresolved_weak = Section {
        iz: section.iz / 16.0,
        ..section.clone()
    };
    let unresolved_strong = Section {
        iy: section.iy / 16.0,
        ..section.clone()
    };
    // 強軸半径157.7199178 mm、弱軸半径39.8489911 mm。
    // 強軸長28,000 mmの確認下限177.5298922に対する短期許容圧縮の上限44.4560022 N/mm²。
    for (section, ly, lz, axial_n, kind, expected, detail, reason_text) in [
        (
            &unresolved_weak,
            40_000.0,
            3000.0,
            -1000.0,
            CheckKind::Provision,
            1.268_070_658_533_047,
            "有効細長比の下限",
            "弱軸断面二次モーメント",
        ),
        (
            &unresolved_strong,
            3000.0,
            10_000.0,
            -1000.0,
            CheckKind::Provision,
            1.254_736_935_790_679_4,
            "有効細長比の下限",
            "強軸断面二次モーメント",
        ),
        (
            &section,
            40_000.0,
            f64::NAN,
            -1000.0,
            CheckKind::Provision,
            1.268_070_658_533_047,
            "有効細長比の下限",
            "弱軸の座屈長さ",
        ),
        (
            &unresolved_weak,
            28_000.0,
            3000.0,
            -500_000.0,
            CheckKind::Axial,
            1.910_169_021_415_162_5,
            "fc上限=44.4560",
            "弱軸断面二次モーメント",
        ),
    ] {
        let ctx = DesignCtx {
            lk_y: Some(ly),
            lk_z: Some(lz),
            ..column_context(&model, LoadTerm::Short)
        };
        let forces = with_forces(
            &weak_bending_only(),
            weak_bending_only().position(),
            [(0, axial_n)],
        );
        let outcomes = SteelDesign
            .check_outcomes(&forces, section, &model.materials[0], &ctx)
            .collect::<Vec<_>>();
        let [CheckOutcome::Checked(result), CheckOutcome::Skipped { reason }] = outcomes.as_slice()
        else {
            panic!("{outcomes:?}");
        };
        let [failure] = result.components.as_slice() else {
            panic!("{result:?}")
        };
        assert_eq!(failure.kind, kind);
        assert!((failure.ratio - expected).abs() < 1e-12, "{failure:?}");
        assert!(failure.detail.contains(detail), "{failure:?}");
        assert!(reason.contains(reason_text), "{reason}");
        if kind == CheckKind::Axial {
            assert!(failure.detail.contains("軸力比の下限"), "{failure:?}");
        }
    }
}

#[test]
fn issue_1943_partial_compression_limit_includes_the_right_hand_transition_value() {
    let model = issue_model();
    let mut section = symmetric_h(200.0, 8.0, 7.0, false);
    section.iz /= 16.0;
    let ctx = DesignCtx {
        lk_y: Some(18_893.123_606_125_55),
        ..column_context(&model, LoadTerm::Short)
    };
    // λはΛの直前。短期fcは左側97.6154 N/mm²付近、右側の上限は97.6425 N/mm²。
    for (n, failure_is_proven) in [(-574_845.44, false), (-575_257.6, true)] {
        let forces = with_forces(
            &weak_bending_only(),
            weak_bending_only().position(),
            [(0, n)],
        );
        let outcomes = SteelDesign
            .check_outcomes(&forces, &section, &model.materials[0], &ctx)
            .collect::<Vec<_>>();
        if failure_is_proven {
            assert!(
                matches!(outcomes.as_slice(), [CheckOutcome::Checked(result), CheckOutcome::Skipped { .. }]
                    if matches!(result.components.as_slice(), [axial]
                        if axial.kind == CheckKind::Axial && axial.detail.contains("fc上限=97.6425"))),
                "{outcomes:?}"
            );
        } else {
            assert!(
                matches!(outcomes.as_slice(), [CheckOutcome::Skipped { .. }]),
                "{outcomes:?}"
            );
        }
    }
}

#[test]
fn issue_1943_invalid_young_modulus_cannot_remove_an_independent_axial_failure() {
    let model = issue_model();
    let section = symmetric_h(200.0, 8.0, 7.0, false);
    let unresolved_weak = Section {
        iz: section.iz / 16.0,
        ..section.clone()
    };
    let forces = with_forces(
        &weak_bending_only(),
        weak_bending_only().position(),
        [(0, -1_600_000.0), (1, 500_000.0)],
    );
    for (sec, young, unresolved_reason) in [
        (&unresolved_weak, 0.0, "有効細長比"),
        (&section, f64::NAN, "幅厚比または限界値"),
    ] {
        let mat = sepika_core::model::Material {
            young,
            ..model.materials[0].clone()
        };
        let outcomes = SteelDesign
            .check_outcomes(&forces, sec, &mat, &column_context(&model, LoadTerm::Short))
            .collect::<Vec<_>>();
        assert!(
            matches!(outcomes.as_slice(), [CheckOutcome::Checked(result), CheckOutcome::Skipped { reason }]
                if reason.contains(unresolved_reason)
                && matches!(result.components.as_slice(), [axial, shear]
                    if axial.kind == CheckKind::Axial
                    && (axial.ratio - 1.156_336_725_254_394).abs() < 1e-12
                    && axial.detail.contains("材料許容上限")
                    && shear.kind == CheckKind::Shear
                    && (shear.ratio - 1.193_398_472_859_164_7).abs() < 1e-12)),
            "{outcomes:?}"
        );
    }
}

#[test]
fn 全断面の軸圧縮は形状と一致する両軸の性能または供給値を使う() {
    let model = issue_model();
    let section = symmetric_h(200.0, 9.0, 7.0, false);
    let compression = |sec: &Section, axial_n| {
        let forces = section_forces(0.5, [axial_n, 0.0, 0.0, 0.0, 0.0, 0.0]);
        check(&model, sec, &forces, LoadTerm::Short, MemberKind::Column)
    };
    for (axial_n, expected) in [
        (-500_000.0, 0.483_916_411_122_677),
        (-1_050_000.0, 1.016_224_463_357_621),
    ] {
        let CheckOutcome::Checked(result) = compression(&section, axial_n) else {
            panic!("全断面の軸圧縮が未算定");
        };
        let axial = &result.components[0];
        assert!((axial.ratio - expected).abs() < 1e-12, "{result:?}");
        assert!(axial.detail.contains("λ=77.684") && axial.detail.contains("fc=164.6854"));
        assert_eq!(result.ok(), expected <= 1.0);
    }
    for (factor, axial_n) in [
        (0.25, -500_000.0),
        (0.0625, -500_000.0),
        (4.0, -1_050_000.0),
    ] {
        let mut changed = section.clone();
        changed.iz *= factor;
        let outcome = compression(&changed, axial_n);
        assert!(
            matches!(&outcome, CheckOutcome::Skipped { reason }
            if reason.contains("有効細長比") && reason.contains("弱軸断面二次モーメントの記録値")),
            "{outcome:?}"
        );
    }
    let mut supplied = section;
    supplied.iz *= 4.0;
    supplied.property_basis.iz = PropertyBasis::Supplied;
    let result = compression(&supplied, -1_050_000.0);
    assert!(
        matches!(&result, CheckOutcome::Checked(r)
        if (r.components[0].ratio - 0.778_163_463_207_265).abs() < 1e-12),
        "{result:?}"
    );
}

#[test]
fn 全断面の軸圧縮が未算定でも確認できた軸と材料とウェブせん断の超過は残す() {
    let model = issue_model();
    let mut section = symmetric_h(200.0, 9.0, 7.0, false);
    section.iz *= 4.0;
    let mut ctx = column_context(&model, LoadTerm::Short);
    ctx.lk_y = Some(40_000.0);
    let forces = section_forces(0.5, [-1_000.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
    let rows: Vec<_> = SteelDesign
        .check_outcomes(&forces, &section, &model.materials[0], &ctx)
        .collect();
    assert!(
        matches!(rows.as_slice(), [CheckOutcome::Checked(r), CheckOutcome::Skipped { reason }]
        if matches!(r.components.as_slice(), [c] if c.kind == CheckKind::Provision
        && c.detail.contains("有効細長比の下限")) && reason.contains("弱軸断面二次モーメント")),
        "{rows:?}"
    );

    ctx.lk_y = None;
    let forces = section_forces(0.5, [-1_500_000.0, 600_000.0, 0.0, 0.0, 0.0, 0.0]);
    let rows: Vec<_> = SteelDesign
        .check_outcomes(&forces, &section, &model.materials[0], &ctx)
        .collect();
    assert!(
        matches!(rows.as_slice(), [CheckOutcome::Checked(r), CheckOutcome::Skipped { reason }]
        if matches!(r.components.as_slice(), [a, s] if a.kind == CheckKind::Axial
        && a.detail.contains("材料許容上限=235.0000") && s.kind == CheckKind::Shear)
        && reason.contains("弱軸断面二次モーメント") && reason.contains("強軸の座屈長さ")),
        "{rows:?}"
    );
}

#[test]
fn 全断面の横座屈は弱軸の形状算定値を照合し全断面引張には使わない() {
    let model = issue_model();
    let mut section = symmetric_h(200.0, 8.0, 13.0, false);
    let bending = |sec: &Section, moment_nmm| {
        let forces = section_forces(0.5, [24_576.0, 0.0, 0.0, 0.0, 0.0, moment_nmm]);
        check(&model, sec, &forces, LoadTerm::Short, MemberKind::Column)
    };
    let mz_nmm = 245_724_090.45;
    let result = bending(&section, mz_nmm);
    assert!(
        matches!(&result, CheckOutcome::Checked(r) if !r.ok()
        && r.components[0].detail.contains("fbX=192.4121")
        && (r.components[0].ratio - 1.096_604_659_751_208).abs() < 1e-12),
        "{result:?}"
    );
    section.iz *= 100.0;
    for basis in [PropertyBasis::Shape, PropertyBasis::PendingShape] {
        section.property_basis.iz = basis;
        let outcome = bending(&section, mz_nmm);
        assert!(
            matches!(&outcome, CheckOutcome::Skipped { reason }
            if reason.contains("横座屈") && reason.contains("弱軸断面二次モーメント")),
            "{outcome:?}"
        );
        assert!(matches!(bending(&section, 1e6), CheckOutcome::Checked(r)
            if r.ok() && r.basis.contains("全断面引張")));
    }
    section.property_basis.iz = PropertyBasis::Supplied;
    let result = bending(&section, mz_nmm);
    assert!(
        matches!(&result, CheckOutcome::Checked(r) if r.ok()
        && r.components[0].detail.contains("fbX=234.7764")
        && r.components[0].detail.contains("式(6.4) 曲げ圧縮側=0.8987")
        && (r.components[0].ratio - 0.923_404_255_306_796).abs() < 1e-12),
        "{result:?}"
    );
}

#[test]
fn 全断面の細長比が未算定でも独立した同一点と二方向せん断の超過は残す() {
    let model = issue_model();
    let mut section = symmetric_h(200.0, 8.0, 13.0, false);
    let ctx = column_context(&model, LoadTerm::Short);
    let outcomes = |sec: &Section, values| {
        SteelDesign
            .check_outcomes(&section_forces(0.5, values), sec, &model.materials[0], &ctx)
            .collect::<Vec<_>>()
    };
    for iz in [4.0 * section.iz, f64::NAN] {
        section.iz = iz;
        for (n, qy, qz, expected, detail) in [
            (
                -1_000_000.0,
                360_000.0,
                0.0,
                1.027_749_752_279_755,
                "式(5.24)",
            ),
            (
                -1_000.0,
                0.0,
                500_000.0,
                1.063_042_766_582_223,
                "せん断比=1.0630",
            ),
        ] {
            let rows = outcomes(&section, [n, qy, qz, 0.0, 0.0, 0.0]);
            assert!(
                matches!(rows.as_slice(), [CheckOutcome::Checked(r), CheckOutcome::Skipped { reason }]
                if matches!(r.components.as_slice(), [c] if c.kind == CheckKind::Shear
                && c.detail.contains(detail) && (c.ratio - expected).abs() < 1e-12)
                && reason.contains("弱軸断面二次モーメント")),
                "{rows:?}"
            );
        }
    }
    let mut invalid = symmetric_h(200.0, 8.0, 13.0, false);
    invalid.iz *= 0.25;
    for values in [
        [-1_000_000.0, 360_000.0, 0.0, 0.0, 1e6, 0.0],
        [-1_000_000.0, 360_000.0, 0.0, 1e6, 0.0, 0.0],
    ] {
        let rows = outcomes(&invalid, values);
        assert!(
            matches!(rows.as_slice(), [CheckOutcome::Skipped { .. }]),
            "{rows:?}"
        );
    }
    invalid.iy *= 0.25;
    let rows = outcomes(&invalid, [-1_000_000.0, 360_000.0, 0.0, 0.0, 0.0, 10e6]);
    assert!(
        matches!(rows.as_slice(), [CheckOutcome::Skipped { .. }]),
        "{rows:?}"
    );
}

#[test]
fn 全断面の細長比が未算定でも照査位置の材料上限で軸圧縮の超過を判定する() {
    let model = issue_model();
    let section = symmetric_h(200.0, 8.0, 13.0, false);
    let mat = &model.materials[0];
    let mut center = section.clone();
    center.iz *= 4.0;
    let mut higher = mat.clone();
    higher.name = "SN490B".into();
    higher.fy = None;
    let mut ctx = column_context(&model, LoadTerm::Short);
    ctx.steel_buckling_section = Some(Box::new((center, higher)));
    let forces = section_forces(0.5, [-2_000_000.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
    let rows: Vec<_> = SteelDesign
        .check_outcomes(&forces, &section, mat, &ctx)
        .collect();
    assert!(
        matches!(rows.as_slice(), [CheckOutcome::Checked(r), CheckOutcome::Skipped { reason }]
        if matches!(r.components.as_slice(), [c] if c.kind == CheckKind::Axial
        && c.detail.contains("材料許容上限=235.0000") && (c.ratio - 1.038_896_276_595_745).abs() < 1e-12)
        && reason.contains("弱軸断面二次モーメント")),
        "{rows:?}"
    );
}

#[test]
fn 全断面の弱軸性能が不明でも確認済みの強軸性能で材料上限の超過を判定する() {
    let model = issue_model();
    let mut section = symmetric_h(200.0, 8.0, 13.0, false);
    section.iz *= 4.0;
    let ctx = column_context(&model, LoadTerm::Short);
    let forces = section_forces(0.5, [-1_000.0, 0.0, 0.0, 0.0, 0.0, 300e6]);
    let check = |sec: &Section| {
        SteelDesign
            .check_outcomes(&forces, sec, &model.materials[0], &ctx)
            .collect::<Vec<_>>()
    };
    for (basis, expected) in [
        (PropertyBasis::Shape, 1.111_781_465_373_194),
        (PropertyBasis::Supplied, 1.058_839_490_831_613),
    ] {
        if basis == PropertyBasis::Supplied {
            section.iy *= 1.05;
        }
        section.property_basis.iy = basis;
        section.property_basis.depth = basis;
        let rows = check(&section);
        assert!(
            matches!(rows.as_slice(), [CheckOutcome::Checked(r), CheckOutcome::Skipped { reason }]
            if matches!(r.components.as_slice(), [c] if c.kind == CheckKind::Bending
            && c.detail.contains("材料許容上限=235.0000") && (c.ratio - expected).abs() < 1e-12)
            && reason.contains("弱軸断面二次モーメント")),
            "{rows:?}"
        );
    }
    section.depth *= 2.0;
    assert!(matches!(
        check(&section).as_slice(),
        [CheckOutcome::Skipped { .. }]
    ));
}

#[test]
fn 全断面の強軸曲げは照査位置と座屈用断面のそれぞれで必要な性能を確認する() {
    let model = issue_model();
    let section = symmetric_h(200.0, 8.0, 13.0, false);
    let mut changed = section.clone();
    changed.iy *= 2.0;
    let bending = section_forces(0.5, [0.0, 0.0, 0.0, 0.0, 0.0, 240e6]);
    let outcome = check(
        &model,
        &changed,
        &bending,
        LoadTerm::Short,
        MemberKind::Column,
    );
    assert!(
        matches!(&outcome, CheckOutcome::Skipped { reason }
        if reason.contains("強軸断面二次モーメント")),
        "{outcome:?}"
    );
    let mat = &model.materials[0];
    let mut ctx = column_context(&model, LoadTerm::Short);
    ctx.steel_buckling_section = Some(Box::new((changed, mat.clone())));
    let outcome = SteelDesign.check(&bending, &section, mat, &ctx);
    assert!(
        matches!(&outcome, CheckOutcome::Skipped { reason }
        if reason.contains("強軸断面二次モーメント")),
        "{outcome:?}"
    );

    let mut center = section.clone();
    center.depth *= 2.0;
    ctx.steel_buckling_section = Some(Box::new((center, mat.clone())));
    let compression = with_forces(&bending, 0.5, [(0, -1_000.0)]);
    let outcome = SteelDesign.check(&compression, &section, mat, &ctx);
    assert!(
        matches!(&outcome, CheckOutcome::Skipped { reason }
        if reason.contains("横座屈") && reason.contains("断面せい")),
        "{outcome:?}"
    );
}

fn issue_model() -> Model {
    input::cantilever(
        issue_forces().components()[0].unwrap(),
        issue_forces().components()[5].unwrap(),
        issue_forces().components()[2].unwrap(),
    )
}

fn column_context(model: &Model, term: LoadTerm) -> DesignCtx {
    DesignCtx {
        term,
        kind: MemberKind::Column,
        length: 3000.0,
        lk_y: Some(3000.0),
        lk_z: Some(3000.0),
        column_lateral_buckling_length: Some(Ok(3000.0)),
        lb: Some(1000.0),
        steel_attr: Some(sepika_core::model::SteelDesignAttr {
            elem: model.elements[0].id,
            lb_direct: None,
            lateral_brace_count: None,
            column_lateral_buckling_end_supports: None,
            lk_y_direct: None,
            lk_z_direct: None,
            shear_areas_mm2: [None; 2],
        }),
        ..Default::default()
    }
}

fn check(
    model: &Model,
    section: &Section,
    forces: &MemberForcesAt,
    term: LoadTerm,
    kind: MemberKind,
) -> CheckOutcome {
    SteelDesign.check(
        forces,
        section,
        &model.materials[0],
        &DesignCtx {
            kind,
            ..column_context(model, term)
        },
    )
}

#[test]
fn other_tension_cases_keep_their_ratios_without_reporting_the_strong_axis_formulas() {
    let model = issue_model();
    for (my, mz, expected) in [
        (0.0, 0.0, 0.039_997_506_648_936_17),
        (3e6, 0.0, 0.113_579_520_415_849_69),
        (f64::MIN_POSITIVE, 215e6, 1.013_233_080_307_559_5),
    ] {
        let forces = with_forces(
            &issue_forces(),
            issue_forces().position(),
            [(4, my), (5, mz), (2, 0.0)],
        );
        let outcome = check(
            &model,
            &model.sections[0],
            &forces,
            LoadTerm::Short,
            MemberKind::Column,
        );
        let CheckOutcome::Checked(result) = outcome else {
            panic!("{outcome:?}");
        };
        assert!((result.ratio() - expected).abs() < 1e-12, "{result:?}");
        assert!(!result.basis.contains("式(6.3)"), "{result:?}");
        assert!(
            !result.components[0].detail.contains("式(6.4)"),
            "{result:?}"
        );
    }
}

#[test]
fn tension_and_strong_bending_keep_lateral_support_limits() {
    let model = issue_model();
    let forces = with_forces(
        &issue_forces(),
        issue_forces().position(),
        [(5, 215e6), (2, 0.0)],
    );
    let mut ctx = column_context(&model, LoadTerm::Short);
    let support_reason = "横座屈長さは未算定です";
    ctx.column_lateral_buckling_length = Some(Err(support_reason));
    let outcome = SteelDesign.check(&forces, &model.sections[0], &model.materials[0], &ctx);
    assert!(matches!(outcome, CheckOutcome::Skipped { reason } if reason.contains(support_reason)));

    let outcome = SteelDesign.check(
        &with_forces(&forces, forces.position(), [(5, 300e6)]),
        &model.sections[0],
        &model.materials[0],
        &ctx,
    );
    let CheckOutcome::Checked(result) = outcome else {
        panic!("{outcome:?}");
    };
    assert!(result.basis.contains(support_reason), "{result:?}");
    assert!(
        (result.ratio() - 1.151_778_972_022_13).abs() < 1e-12,
        "{result:?}"
    );
    for detail in [
        "fbX上限=235.0000",
        "式(6.3) 引張側=1.1518",
        "式(6.4) 曲げ圧縮側=未算定",
        "軸曲げ比の下限=1.1518",
    ] {
        assert!(result.components[0].detail.contains(detail), "{result:?}");
    }
}

#[test]
fn strong_bending_with_weak_shear_requires_known_flange_dimensions() {
    let model = issue_model();
    let mut section = model.sections[0].clone();
    section.shape = None;
    section.property_basis.j = PropertyBasis::Supplied;
    let base = issue_forces();
    for term in [LoadTerm::Long, LoadTerm::Short] {
        for (n, condition) in [
            (77_000.0, "引張軸力が同時に作用"),
            (-77_000.0, "圧縮軸力または軸力なしのH形鋼柱"),
            (-0.0, "圧縮軸力または軸力なしのH形鋼柱"),
        ] {
            for (qy, qz, my, mz) in [
                (0.0, 365_000.0, 0.0, 50e6),
                (200_000.0, -365_000.0, 3e6, -50e6),
                (0.0, f64::MIN_POSITIVE, 0.0, 50e6),
            ] {
                let forces = with_forces(
                    &base,
                    base.position(),
                    [(0, n), (1, qy), (2, qz), (4, my), (5, mz)],
                );
                let outcome = check(&model, &section, &forces, term, MemberKind::Column);
                assert!(
                    matches!(&outcome, CheckOutcome::Skipped { reason }
                        if reason.contains(condition)
                            && reason.contains(UNAVAILABLE)),
                    "{outcome:?}"
                );
            }
        }
    }
}

#[test]
fn weak_shear_envelope_detects_flange_overstress_with_compression_or_zero_axial_force() {
    let model = issue_model();
    let section = &model.sections[0];
    // N=-77 kN では圧縮座屈込みの短期 fc=183.0658305530364 N/mm²。
    // 両ケース共通の短期 fb=192.39178419675545 N/mm²、Z=1148243.413333333 mm³。
    for (n, mz, expected) in [
        (
            -77_000.0,
            167e6,
            9.3994140625 / 183.0658305530364 + 145.439545361903 / 192.39178419675545,
        ),
        (0.0, 177e6, 177e6 / 1148243.413333333 / 192.39178419675545),
    ] {
        let forces = with_forces(
            &issue_forces(),
            issue_forces().position(),
            [(0, n), (5, mz)],
        );
        let outcome = check(
            &model,
            section,
            &forces,
            LoadTerm::Short,
            MemberKind::Column,
        );
        let CheckOutcome::Checked(result) = outcome else {
            panic!("{outcome:?}")
        };
        let shear = result
            .components
            .iter()
            .find(|c| c.kind == CheckKind::Shear)
            .unwrap();
        let expected_envelope = if n == 0.0 {
            1.01611051987348
        } else {
            1.0180097018
        };
        assert!((shear.ratio - expected_envelope).abs() < 1e-8, "{shear:?}");
        let axial_only = check(
            &model,
            section,
            &with_forces(&forces, forces.position(), [(2, 0.0)]),
            LoadTerm::Short,
            MemberKind::Column,
        );
        let CheckOutcome::Checked(result) = axial_only else {
            panic!("{axial_only:?}");
        };
        assert!(
            (result.components[0].ratio - expected).abs() < 1e-12,
            "{result:?}"
        );
    }
}

#[test]
fn confirmed_axial_bending_and_slenderness_failures_are_preserved_with_flange_shear() {
    let model = issue_model();
    let section = &model.sections[0];
    for n in [-77_000.0, 0.0] {
        let forces = with_forces(
            &issue_forces(),
            issue_forces().position(),
            [(0, n), (5, 250e6)],
        );
        let outcome = check(
            &model,
            section,
            &forces,
            LoadTerm::Short,
            MemberKind::Column,
        );
        let CheckOutcome::Checked(result) = outcome else {
            panic!("{outcome:?}")
        };
        assert!(!result.ok());
        assert!(result
            .components
            .iter()
            .any(|c| c.kind == CheckKind::Shear && c.ratio > 1.0));
        assert_eq!(result.components[0].kind, CheckKind::AxialBending);
        let expected =
            n.abs() / 8192.0 / 183.0658305530364 + 250e6 / 1148243.413333333 / 192.39178419675545;
        assert!(
            (result.components[0].ratio - expected).abs() < 1e-12,
            "{result:?}"
        );
    }

    let outcome = SteelDesign.check(
        &with_forces(&issue_forces(), issue_forces().position(), [(0, -77_000.0)]),
        section,
        &model.materials[0],
        &DesignCtx {
            kind: MemberKind::Column,
            length: 12_000.0,
            lk_y: Some(12_000.0),
            lk_z: Some(12_000.0),
            ..Default::default()
        },
    );
    let CheckOutcome::Checked(result) = outcome else {
        panic!("{outcome:?}")
    };
    assert!(!result.ok());
    assert!(!result.basis.contains(UNAVAILABLE), "{result:?}");
    assert_eq!(result.components.len(), 1);
    assert_eq!(result.components[0].kind, CheckKind::Provision);
    assert!(
        (result.ratio() - 12_000.0 / 46.01992322172358 / 200.0).abs() < 1e-12,
        "{result:?}"
    );
}

#[test]
fn zero_weak_shear_preserves_axial_bending_ratio_in_the_issue_example() {
    let model = issue_model();
    let forces = with_forces(&issue_forces(), issue_forces().position(), [(2, -0.0)]);
    let outcome = check(
        &model,
        &model.sections[0],
        &forces,
        LoadTerm::Short,
        MemberKind::Column,
    );
    let CheckOutcome::Checked(result) = outcome else {
        panic!("{outcome:?}");
    };
    let axial_bending = result
        .components
        .iter()
        .find(|component| component.kind == CheckKind::AxialBending)
        .unwrap();
    // 独立算術の N/A、Mz/Z、短期 fb は順に 9.3994140625、145.439545361903、192.39178419675545 N/mm²。
    let expected = 0.707_099_483_8;
    assert!((axial_bending.ratio - expected).abs() < 1e-8, "{result:?}");
}

#[test]
fn approved_h_checks_and_independent_box_and_brace_checks_remain_available() {
    let model = issue_model();
    let rolled = &model.sections[0];
    let box_section = SectionShape::SteelBox {
        height: 400.0,
        width: 200.0,
        thick: 13.0,
        horizontal_thick: 13.0,
        corner_r: Some(0.0),
    }
    .to_section(SectionId(0), rolled.name.clone());
    for n in [77_000.0, -77_000.0, 0.0] {
        let issue_forces = with_forces(&issue_forces(), issue_forces().position(), [(0, n)]);
        for (section, forces, kind) in [
            (
                rolled,
                &with_forces(
                    &issue_forces,
                    issue_forces.position(),
                    [(5, 0.0), (4, 3e6), (2, 0.0)],
                ),
                MemberKind::Column,
            ),
            (
                rolled,
                &with_forces(
                    &issue_forces,
                    issue_forces.position(),
                    [(2, 0.0), (1, 50_000.0)],
                ),
                MemberKind::Column,
            ),
            (rolled, &issue_forces, MemberKind::Brace),
            (
                &box_section,
                &with_forces(&issue_forces, issue_forces.position(), [(2, 0.0)]),
                MemberKind::Column,
            ),
        ] {
            let outcome = check(&model, section, forces, LoadTerm::Short, kind);
            assert!(matches!(&outcome, CheckOutcome::Checked(_)), "{outcome:?}");
        }
        let torsion = check(
            &model,
            rolled,
            &with_forces(&issue_forces, issue_forces.position(), [(3, 1.0)]),
            LoadTerm::Short,
            MemberKind::Column,
        );
        assert!(matches!(torsion, CheckOutcome::Skipped { reason }
            if reason.contains("ねじりモーメントMx") && !reason.contains(UNAVAILABLE)));
    }
}
