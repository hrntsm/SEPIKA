use sepika_core::ids::{MaterialId, SectionId};
use sepika_core::model::{Material, MaterialCategory, Section};
use sepika_design_jp::{
    floor, CheckOutcome, DesignCheck, DesignCtx, MemberForcesAt, MemberKind, SteelDesign,
};

fn material(name: &str, fy: Option<f64>) -> Material {
    Material {
        id: MaterialId(0),
        name: name.into(),
        category: MaterialCategory::Steel,
        young: 205_000.0,
        poisson: 0.3,
        density: 7.85e-9,
        shear: None,
        fc: None,
        fy,
        strength_factor: None,
        concrete_class: Default::default(),
    }
}

#[test]
fn issue601_table_strength_uses_actual_maximum_thickness_and_ignores_saved_fy() {
    use sepika_core::section_shape::SectionShape;
    use sepika_design_jp::material_strength::section_steel_f;
    for (web_mm, flange_mm, expected) in [
        (40.0, 12.0, 235.0),
        (12.0, 40.0, 235.0),
        (40.0001, 12.0, 215.0),
        (12.0, 50.0, 215.0),
    ] {
        let sec = SectionShape::SteelH {
            height: 600.0,
            width: 300.0,
            web_thick: web_mm,
            flange_thick: flange_mm,
            root_r: Some(0.0),
        }
        .to_section(SectionId(0), "H実厚".into());
        for fy in [None, Some(235.0), Some(999.0)] {
            assert_eq!(
                section_steel_f(&sec, Some(&material("SS400", fy))).unwrap(),
                expected
            );
        }
    }
}

#[test]
fn unknown_grade_does_not_use_direct_fy_even_with_valid_thickness() {
    use sepika_core::material_grade::resolve_steel_f;
    use sepika_core::section_shape::SectionShape;
    use sepika_design_jp::material_strength::section_steel_f;
    let sec = Section::zero(SectionId(0), "断面諸量直接入力".into());
    assert!(
        section_steel_f(&sec, Some(&material("直接鋼材", Some(277.0))))
            .unwrap_err()
            .contains("対応リスト")
    );
    for fy in [
        None,
        Some(0.0),
        Some(-1.0),
        Some(f64::NAN),
        Some(f64::INFINITY),
        Some(277.0),
    ] {
        let error = resolve_steel_f(Some(&material("直接鋼材", fy)), Some(20.0)).unwrap_err();
        assert!(error.contains("対応リスト"));
        assert!(error.contains("直接鋼材"));
    }
    for invalid in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        let shape = SectionShape::SteelH {
            height: 600.0,
            width: 300.0,
            web_thick: invalid,
            flange_thick: 50.0,
            root_r: Some(0.0),
        };
        let sec = Section {
            shape: Some(shape),
            ..sec.clone()
        };
        assert!(section_steel_f(&sec, Some(&material("SS400", Some(235.0)))).is_err());
    }
}

#[test]
fn issue601_missing_wrong_material_and_known_out_of_range_do_not_fall_back() {
    use sepika_core::material_grade::resolve_steel_f;
    assert!(resolve_steel_f(None, Some(50.0))
        .unwrap_err()
        .contains("未割当"));
    let mut nonsteel = material("SS400", Some(235.0));
    nonsteel.category = MaterialCategory::Concrete;
    assert!(resolve_steel_f(Some(&nonsteel), Some(50.0))
        .unwrap_err()
        .contains("鋼材ではありません"));
    for name in ["SS400", "SN490B", "SM520C"] {
        for thickness in [
            None,
            Some(0.0),
            Some(-1.0),
            Some(f64::NAN),
            Some(f64::INFINITY),
            Some(100.0001),
        ] {
            assert!(
                resolve_steel_f(Some(&material(name, Some(999.0))), thickness).is_err(),
                "{name} {thickness:?}"
            );
        }
    }
    assert_eq!(
        resolve_steel_f(Some(&material("SS400", None)), Some(100.0)).unwrap(),
        215.0
    );
    let bcp = material("BCP325", Some(999.0));
    for thickness in [12.0, 40.0] {
        assert_eq!(resolve_steel_f(Some(&bcp), Some(thickness)).unwrap(), 325.0);
    }
    for thickness in [11.999, 40.001, 100.0001] {
        assert!(resolve_steel_f(Some(&bcp), Some(thickness)).is_err());
    }
}

#[test]
fn issue601_supplied_properties_do_not_hide_invalid_actual_dimensions() {
    use sepika_core::section_shape::SectionShape;
    use sepika_design_jp::material_strength::section_steel_f;
    for shape in [
        SectionShape::SteelH {
            height: 0.0,
            width: 300.0,
            web_thick: 12.0,
            flange_thick: 20.0,
            root_r: Some(0.0),
        },
        SectionShape::SteelPipe {
            outer_dia: 20.0,
            thick: 12.0,
        },
        SectionShape::SteelFlatBar {
            width: f64::NAN,
            thick: 12.0,
        },
        SectionShape::SteelH {
            height: 40.0,
            width: 300.0,
            flange_thick: 20.0,
            web_thick: 12.0,
            root_r: Some(0.0),
        },
    ] {
        let sec = Section {
            shape: Some(shape),
            area: 10_000.0,
            iy: 1.0e8,
            iz: 1.0e8,
            depth: 600.0,
            width: 300.0,
            ..Section::zero(SectionId(0), "供給性能と不正形状".into())
        };
        assert!(section_steel_f(&sec, Some(&material("SS400", Some(235.0)))).is_err());
    }
}

#[test]
fn joist_checks_web_and_supports_separately_and_requires_bolts() {
    use sepika_core::model::{BeamSupport, SecondaryBeamBoltConnection};
    use sepika_core::section_shape::SectionShape;
    let steel = material("SS400", Some(235.0));
    let section = |web_thick| {
        SectionShape::SteelH {
            height: 400.0,
            width: 200.0,
            web_thick,
            flange_thick: 13.0,
            root_r: Some(0.0),
        }
        .to_section(SectionId(0), "B1".into())
    };
    let bolts = SecondaryBeamBoltConnection {
        count: 8,
        surface_treatment_confirmed: true,
        concentric_shear_only_confirmed: true,
        ..Default::default()
    };
    let check = |tw, q, connection| {
        floor::design_beam_from_forces(
            &section(tw),
            &steel,
            connection,
            BeamSupport::Pinned,
            4000.0,
            &sepika_load::floor::BeamExtremes {
                m_max: 10.0e6,
                q_max: q,
                deflection: 1.0,
                w_equiv: 0.0,
            },
            [q, -q],
        )
    };
    let zero = SecondaryBeamBoltConnection::default();
    for connection in [None, Some(&zero)] {
        assert!(check(8., 300_000., connection).unwrap_err().contains("B1"));
    }
    let below = check(8., 289_000., Some(&bolts)).unwrap();
    assert!(below.ok && !below.unchecked);
    let above = check(8., 300_000., Some(&bolts)).unwrap();
    assert!(!above.ok && !above.unchecked);
    assert!(above.bolts.unwrap().max_ratio().unwrap() < 1.0);
    assert!((above.ratio - 1.036466574).abs() < 1e-7);
    assert_eq!(above.ratio, above.web_shear.unwrap().ratio);
    let slender = check(4., 50_000., Some(&bolts)).unwrap();
    assert!(slender.unchecked && !slender.ok);
    assert!(slender.web_shear_issue.unwrap().contains("d/t"));
    let exceeded = check(4., 150_000., Some(&bolts)).unwrap();
    assert!(exceeded.unchecked && !exceeded.ok);
    assert!(exceeded.web_shear.unwrap().ratio > 1.0);
}

#[test]
fn issue601_thick_secondary_and_primary_use_the_same_table_strength() {
    let material = Material {
        id: MaterialId(0),
        name: "SS400".into(),
        category: MaterialCategory::Steel,
        young: 205_000.0,
        poisson: 0.3,
        density: 7.85e-9,
        shear: None,
        fc: None,
        fy: Some(235.0),
        strength_factor: None,
        concrete_class: Default::default(),
    };
    let section = Section {
        area: 10_000.0,
        iy: 1.0e8,
        iz: 1.0e8,
        depth: 400.0,
        width: 200.0,
        thickness: Some(50.0),
        ..Section::zero(SectionId(0), "実厚50mm".into())
    };
    let connection = sepika_core::model::SecondaryBeamBoltConnection {
        count: 2,
        surface_treatment_confirmed: true,
        concentric_shear_only_confirmed: true,
        ..Default::default()
    };
    let secondary = floor::design_beam_from_forces(
        &section,
        &material,
        Some(&connection),
        sepika_core::model::BeamSupport::Pinned,
        4000.0,
        &sepika_load::floor::BeamExtremes {
            m_max: 75.0e6,
            q_max: 0.0,
            deflection: 0.0,
            w_equiv: 0.0,
        },
        [0.0; 2],
    )
    .unwrap();
    assert!(secondary.unchecked && secondary.web_shear.is_none());
    assert!((secondary.bending_ratio - 1.0465116279069768).abs() < 1e-12);
    assert!(!secondary.ok);
    assert_eq!(
        sepika_design_jp::steel_f_value_prefix("SS400", 50.0),
        Some(215.0)
    );
    let forces = MemberForcesAt::from_components(
        0.5,
        [
            Some(1.5e6),
            Some(0.0),
            Some(0.0),
            Some(0.0),
            Some(0.0),
            Some(0.0),
        ],
    )
    .unwrap();
    let context = DesignCtx {
        kind: MemberKind::Brace,
        ..Default::default()
    };
    let CheckOutcome::Checked(primary) = SteelDesign.check(&forces, &section, &material, &context)
    else {
        panic!("通常材が未検定")
    };
    assert!((primary.ratio() - 1.0465116279069768).abs() < 1e-12);
    let missing_thickness = Section {
        thickness: None,
        ..section
    };
    assert!(
        matches!(SteelDesign.check(&forces, &missing_thickness, &material, &context), CheckOutcome::Skipped { reason } if reason.contains("実板厚"))
    );
    assert!(floor::beam_steel_e_and_ft(&missing_thickness, Some(&material)).is_err());
    assert!(floor::beam_steel_e_and_ft(&missing_thickness, None).is_err());
}

fn primary_model() -> sepika_core::model::Model {
    use sepika_core::ids::{ElemId, NodeId};
    use sepika_core::model::*;
    use sepika_core::section_shape::SectionShape;
    let mut section = SectionShape::SteelH {
        height: 600.0,
        width: 300.0,
        web_thick: 12.0,
        flange_thick: 50.0,
        root_r: Some(0.0),
    }
    .to_section(SectionId(0), "鋼断面".into());
    section.material = Some(MaterialId(0));
    sepika_core::model::Model {
        sections: vec![section],
        materials: vec![material("SS400", Some(235.0))],
        elements: vec![ElementData {
            id: ElemId(0),
            kind: ElementKind::Beam,
            nodes: smallvec::smallvec![NodeId(0), NodeId(1)],
            section: Some(SectionId(0)),
            local_axis: LocalAxis {
                ref_vector: [0.0, 1.0, 0.0],
            },
            end_cond: [EndCondition::Fixed; 2],
            force_regime: ForceRegime::default(),
            rigid_zone: RigidZone::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        }],
        ..Default::default()
    }
}

#[test]
fn steel_products_use_their_certified_section_types() {
    use sepika_core::section_shape::SectionShape;
    use sepika_design_jp::material_strength::section_steel_f;

    let pipe = SectionShape::SteelPipe {
        outer_dia: 400.0,
        thick: 22.0,
    }
    .to_section(SectionId(0), "円形鋼管".into());
    for name in [
        "BCR295", "JBCR295", "BCP235", "BCP325", "LY225", "SA440", "TMCP325", "TMCP355", "TMCP385",
        "TMCP440",
    ] {
        let error = section_steel_f(&pipe, Some(&material(name, Some(295.0)))).unwrap_err();
        assert!(error.contains(name));
    }
    let square = SectionShape::SteelBox {
        height: 720.0,
        width: 720.0,
        thick: 24.0,
        horizontal_thick: 24.0,
        corner_r: Some(60.0),
    };
    let section = square.to_section(SectionId(0), "角形鋼管".into());
    for name in ["BCR295", "JBCR295", " JBCR295 "] {
        assert_eq!(
            section_steel_f(&section, Some(&material(name, None))).unwrap(),
            295.0
        );
        assert_eq!(
            sepika_design_jp::secondary::width_thickness::s_member_rank_by_kihon(
                &square,
                sepika_design_jp::secondary::width_thickness::SteelMemberUse::Column,
                name,
            ),
            Some(sepika_design_jp::secondary::holding_capacity::MemberRank::FA)
        );
    }
}

#[test]
fn public_batch_rejects_invalid_steel_inputs_even_without_force_rows() {
    use sepika_design_jp::run_member_design_checks;
    let base = primary_model();
    for case in 0..7 {
        let mut model = base.clone();
        match case {
            0 => model.sections[0].material = None,
            1 => model.sections[0].material = Some(MaterialId(99)),
            2 => model.materials[0].category = MaterialCategory::Concrete,
            3 => model.elements[0].section = None,
            4 => model.elements[0].section = Some(SectionId(99)),
            5 => {
                model.sections[0].shape = None;
                model.sections[0].thickness = None;
            }
            6 => {
                model.sections[0].shape = None;
                model.sections[0].thickness = Some(101.0);
            }
            _ => unreachable!(),
        }
        let error = run_member_design_checks(&model, &[], &[], &Default::default()).unwrap_err();
        if matches!(case, 3 | 4) {
            assert!(error.contains("部材 ID 0"), "case={case}: {error}");
            assert!(error.contains("断面"), "case={case}: {error}");
        } else {
            assert!(error.contains("部材 0"), "case={case}: {error}");
        }
    }
    let mut known_no_fy = base;
    known_no_fy.materials[0].fy = None;
    assert!(run_member_design_checks(&known_no_fy, &[], &[], &Default::default()).is_ok());
}

#[test]
fn public_batch_records_unsupported_material_and_keeps_supported_checks() {
    use sepika_core::dof::Dof6Mask;
    use sepika_core::ids::{ElemId, NodeId};
    use sepika_core::model::{ElementKind, FrameSectionUse, Node};
    use sepika_element::frame::beam::MemberForces;

    let mut model = primary_model();
    model.nodes = [[0.0, 0.0, 0.0], [1000.0, 0.0, 0.0]]
        .into_iter()
        .enumerate()
        .map(|(i, coord)| Node {
            id: NodeId(i as u32),
            coord,
            restraint: Dof6Mask::FIXED,
            mass: None,
            story: None,
            support_spring: None,
        })
        .collect();
    let mut custom = material("直接鋼材", Some(277.0));
    custom.id = MaterialId(1);
    model.materials.push(custom);
    model.sections[0].frame_use = Some(FrameSectionUse::Brace);
    let mut other_section = model.sections[0].clone();
    other_section.id = SectionId(1);
    other_section.material = Some(MaterialId(1));
    model.sections.push(other_section);
    model.elements[0].kind = ElementKind::Brace {
        tension_only: false,
    };
    let mut other_member = model.elements[0].clone();
    other_member.id = ElemId(1);
    other_member.section = Some(SectionId(1));
    model.elements.push(other_member);
    let forces = MemberForces {
        at: vec![(0.5, [100_000.0, 0.0, 0.0, 0.0, 0.0, 0.0])],
    };
    let report = sepika_design_jp::run_member_design_checks(
        &model,
        &[(ElemId(0), forces)],
        &[],
        &Default::default(),
    )
    .unwrap();
    assert!(report.member_checks.iter().any(|(id, _, outcome)| {
        *id == ElemId(0) && matches!(outcome, CheckOutcome::Checked(_))
    }));
    assert!(report.member_checks.iter().any(|(id, _, outcome)| {
        *id == ElemId(1)
            && matches!(outcome, CheckOutcome::Skipped { reason } if reason.contains("直接鋼材"))
    }));
}

#[test]
fn shared_secondary_inputs_reject_missing_and_wrong_assignments_and_preserve_rc_exclusion() {
    use sepika_core::model::SecondaryMember;
    let mut model = primary_model();
    model.elements.clear();
    model.sections[0].frame_use = Some(sepika_core::model::FrameSectionUse::Beam);
    model.unassigned_beams.push(SecondaryMember {
        section: Some(SectionId(0)),
        ..Default::default()
    });
    assert!(sepika_design_jp::validate_model_steel_inputs(&model).is_ok());
    for reference in [None, Some(MaterialId(99))] {
        model.sections[0].material = reference;
        let error = sepika_design_jp::validate_model_steel_inputs(&model).unwrap_err();
        assert!(error.contains("小梁 0"));
    }
    model.sections[0].material = Some(MaterialId(0));
    model.materials[0].category = MaterialCategory::Concrete;
    assert!(sepika_design_jp::validate_model_steel_inputs(&model)
        .unwrap_err()
        .contains("鋼材ではありません"));
    model.sections[0].shape = None;
    assert!(
        floor::secondary_beam_steel_e_and_ft(&model, &model.unassigned_beams[0])
            .unwrap()
            .is_none()
    );
    model.unassigned_beams[0].section = None;
    assert!(sepika_design_jp::validate_model_steel_inputs(&model)
        .unwrap_err()
        .contains("断面"));
}
