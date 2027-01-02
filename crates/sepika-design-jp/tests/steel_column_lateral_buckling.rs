use sepika_core::model::Model;
use sepika_design_jp::design_load::MemberLoadSource;
use sepika_design_jp::member_design_check::{run_member_design_checks, MemberDesignCheckOptions};
use sepika_design_jp::{CheckKind, CheckOutcome, LoadTerm};

#[path = "fixtures/steel_h_column_combined_model.rs"]
mod combined_column;

#[path = "fixtures/steel_column_lateral_buckling_model.rs"]
mod input;

#[path = "fixtures/steel_column_with_slab_model.rs"]
mod slab;

fn checks(model: &Model, mz_nmm: f64) -> Result<Vec<CheckOutcome>, String> {
    let mut model = model.clone();
    model.load_cases = combined_column::cantilever(0.0, 0.0, 0.0).load_cases;
    let terms = [(model.load_cases[0].id, 1.0)];
    run_member_design_checks(
        &model,
        &[(model.elements[0].id, input::moments(mz_nmm))],
        &[],
        &MemberDesignCheckOptions {
            term: LoadTerm::Short,
            load: MemberLoadSource::Response(&terms),
            ..Default::default()
        },
    )
    .map(|report| {
        report
            .member_checks
            .into_iter()
            .filter(|(id, _, _)| *id == model.elements[0].id)
            .map(|(_, _, outcome)| outcome)
            .collect()
    })
}

#[test]
fn static_h_column_span_uses_its_verified_distribution() {
    let model = input::column(0.0, true);
    let outcomes = checks(&model, 215e6).unwrap();
    assert_eq!(outcomes.len(), 3);
    for outcome in outcomes {
        let CheckOutcome::Checked(result) = outcome else {
            panic!("{outcome:?}");
        };
        let bending = result
            .components
            .iter()
            .find(|component| component.kind == CheckKind::AxialBending)
            .unwrap();
        assert!(
            result.detail.contains("横座屈長さ lb=3000 mm"),
            "{result:?}"
        );
        assert!(bending.detail.contains("fbX=192.3918 N/mm²"), "{bending:?}");
        assert!(
            (bending.ratio - 0.973_235_573_659).abs() < 1e-8,
            "{bending:?}"
        );
        assert!(result.ok());
    }
}

#[test]
fn short_term_h_column_bending_changes_verdict_across_the_elastic_limit() {
    let mut model = input::column(0.0, false);
    let material = &mut model.materials[0];
    material.name = "SN400B".into();
    material.fy = None;
    material.shear = Some(79_000.0);
    // 独立計算の弾性断面係数 1 148 243.41333 mm³ に 97.6 N/mm² を作用させる。
    let mz_nmm = 112_068_557.141_333;
    for (length_mm, expected_ratio, expected_ok) in [
        (8_050.059_931, 0.999_274_400, true),
        (8_055.338_211, 1.001_544_366, false),
    ] {
        model.nodes[1].coord[2] = length_mm;
        let outcomes = checks(&model, mz_nmm).unwrap();
        assert_eq!(outcomes.len(), 3);
        for outcome in outcomes {
            let CheckOutcome::Checked(result) = outcome else {
                panic!("{outcome:?}");
            };
            let axial_bending = result
                .components
                .iter()
                .find(|component| component.kind == CheckKind::AxialBending)
                .unwrap();
            assert!(
                (axial_bending.ratio - expected_ratio).abs() < 1e-8,
                "{result:?}"
            );
            assert_eq!(result.ok(), expected_ok, "{result:?}");
        }
    }
}

#[test]
fn confirmed_end_supports_use_the_eccentric_physical_length() {
    for (offset_mm, lb_mm, expected, ok) in [
        (0.0, 3000, 0.973_235_573_659, true),
        (500.0, 3500, 1.038_966_459_562, false),
    ] {
        let mut model = input::column(offset_mm, true);
        model.steel_design_attrs[0].lb_direct = Some((450.0, 350.0, 250.0));
        let outcomes = checks(&model, 215e6).unwrap();
        assert_eq!(outcomes.len(), 3);
        for outcome in outcomes {
            let CheckOutcome::Checked(result) = outcome else {
                panic!("{outcome:?}");
            };
            assert!(result.detail.contains(&format!("横座屈長さ lb={lb_mm} mm")));
            assert!(result.detail.contains("中間横補剛なし"));
            assert!(result.detail.contains("梁用のlb直接入力は不使用"));
            let axial_bending = result
                .components
                .iter()
                .find(|component| component.kind == CheckKind::AxialBending)
                .unwrap();
            assert!((axial_bending.ratio - expected).abs() < 1e-11, "{result:?}");
            assert_eq!(result.ok(), ok, "{result:?}");
        }
    }
}

#[test]
fn blank_support_confirmation_does_not_pair_the_default_node_span_with_eccentric_ends() {
    for count in [None, Some(0)] {
        let mut model = input::column(500.0, false);
        model.steel_design_attrs[0].lateral_brace_count = count;
        assert_eq!(
            sepika_design_jp::steel::column_lateral_buckling_length(
                &model,
                &model.elements[0],
                model.steel_design_attrs.first(),
            ),
            Ok(3000.0)
        );
        let outcomes = checks(&model, 215e6).unwrap();
        assert_eq!(outcomes.len(), 3);
        for outcome in outcomes {
            assert!(
                matches!(&outcome, CheckOutcome::Skipped { reason } if reason.contains("両端と実材軸の両端が一致せず")),
                "{outcome:?}"
            );
        }
    }
}

#[test]
fn equal_lengths_do_not_align_a_translated_physical_axis_with_the_default_node_span() {
    let mut model = input::column(0.0, false);
    model.elements[0].end_offsets_mm = [[0.0, 500.0, 0.0]; 2];
    assert_eq!(model.member_length(&model.elements[0]), 3000.0);
    let outcomes = checks(&model, 215e6).unwrap();
    assert!(
        outcomes.iter().all(|outcome| matches!(outcome,
        CheckOutcome::Skipped { reason } if reason.contains("両端と実材軸の両端が一致せず"))),
        "{outcomes:?}"
    );
}

#[test]
fn failure_lower_bound_and_missing_support_are_both_reported() {
    let mut model = input::column(500.0, false);
    model.steel_design_attrs[0].lateral_brace_count = Some(1);
    let outcomes = checks(&model, 300e6).unwrap();
    assert_eq!(outcomes.len(), 6);
    let (pairs, _) = outcomes.as_chunks::<2>();
    for pair in pairs {
        let [CheckOutcome::Checked(result), CheckOutcome::Skipped { reason }] = pair else {
            panic!("{pair:?}");
        };
        assert!(!result.ok());
        let check = &result.components[0];
        assert_eq!(check.kind, CheckKind::AxialBending);
        assert!(check.detail.contains("軸曲げ比の下限"));
        assert!(reason.contains("中間横補剛が入力されています"));
    }
    let outcomes = checks(&model, 0.0).unwrap();
    assert_eq!(outcomes.len(), 3);
    assert!(outcomes
        .iter()
        .all(|outcome| matches!(outcome, CheckOutcome::Checked(result) if result.ok())));
}

#[test]
fn changed_end_conditions_cannot_reuse_the_prior_confirmation() {
    use sepika_core::dof::Dof6Mask;
    use sepika_core::model::{EndCondition, GirderTorsionMode};

    let original = input::column(500.0, true);
    let mut model = original.clone();
    for edit in [
        (|model: &mut Model| model.elements[0].end_offsets_mm[1][2] = 0.0) as fn(&mut Model),
        |model| model.nodes[1].coord[2] -= 250.0,
        |model| model.nodes[1].restraint = Dof6Mask::FREE,
        |model| model.nodes[1].support_spring = Some([1.0; 6]),
        |model| model.elements[0].end_cond[1] = EndCondition::Pinned,
        |model| {
            model.girder_torsion = match model.girder_torsion {
                GirderTorsionMode::ReleaseIEnd => GirderTorsionMode::Keep,
                GirderTorsionMode::Keep => GirderTorsionMode::ReleaseIEnd,
            }
        },
    ] {
        edit(&mut model);
        let outcomes = checks(&model, 215e6).unwrap();
        assert_eq!(outcomes.len(), 3);
        for outcome in outcomes {
            assert!(
                matches!(&outcome, CheckOutcome::Skipped { reason } if reason.contains("実材端の条件が確認時から変わりました")),
                "{outcome:?}"
            );
        }
        model = original.clone();
    }
}

#[test]
fn removing_the_restraint_of_a_direct_rigid_link_partner_requires_reconfirmation() {
    use sepika_core::dof::Dof6Mask;
    use sepika_core::ids::NodeId;
    use sepika_core::model::Constraint;

    let mut model = input::column(500.0, false);
    let mut support = model.nodes[1].clone();
    support.id = NodeId(2);
    support.coord[1] += 1000.0;
    support.restraint = Dof6Mask::FIXED;
    model.nodes.push(support);
    model.nodes[1].restraint = Dof6Mask::FREE;
    model.constraints.push(Constraint::RigidLink {
        master: NodeId(2),
        slaves: vec![NodeId(1)],
        dofs: Dof6Mask::FIXED,
    });
    model.steel_design_attrs[0].column_lateral_buckling_end_supports =
        Some(model.column_end_supports(&model.elements[0]).unwrap());
    let outcomes = checks(&model, 215e6).unwrap();
    assert_eq!(outcomes.len(), 3);
    assert!(outcomes
        .iter()
        .all(|outcome| matches!(outcome, CheckOutcome::Checked(result) if !result.ok())));

    model.nodes[2].restraint = Dof6Mask::FREE;
    let outcomes = checks(&model, 215e6).unwrap();
    assert_eq!(outcomes.len(), 3);
    for outcome in outcomes {
        assert!(
            matches!(&outcome, CheckOutcome::Skipped { reason } if reason.contains("実材端の条件が確認時から変わりました")),
            "{outcome:?}"
        );
    }
}

fn column_with_connected_girder() -> Model {
    use sepika_core::ids::{ElemId, MaterialId, NodeId, SectionId};
    use sepika_core::model::{FrameSectionUse, PropertyBasis};

    let mut model = input::column(500.0, false);
    let mut other_node = model.nodes[1].clone();
    other_node.id = NodeId(2);
    other_node.coord[1] += 3000.0;
    model.nodes.push(other_node);
    let mut girder = model.elements[0].clone();
    girder.id = ElemId(1);
    girder.nodes = [NodeId(1), NodeId(2)].into_iter().collect();
    girder.section = Some(SectionId(1));
    girder.end_offsets_mm = [[0.0; 3]; 2];
    model.elements.push(girder);
    let mut section = model.sections[0].clone();
    section.id = SectionId(1);
    section.frame_use = Some(FrameSectionUse::Girder);
    section.material = Some(MaterialId(1));
    section.property_basis.j = PropertyBasis::Supplied;
    model.sections.push(section);
    let mut material = model.materials[0].clone();
    material.id = MaterialId(1);
    model.materials.push(material);
    model.steel_design_attrs[0].column_lateral_buckling_end_supports =
        Some(model.column_end_supports(&model.elements[0]).unwrap());
    model
}

#[test]
fn only_the_column_and_the_joined_girder_end_affect_support_confirmation() {
    use sepika_core::ids::{ElemId, MaterialId, SectionId};
    use sepika_core::section_shape::SectionShape;
    use sepika_design_jp::steel::column_lateral_buckling_length;

    let confirm = |model: &mut Model| {
        model.steel_design_attrs[0].column_lateral_buckling_end_supports =
            model.column_end_supports(&model.elements[0]);
    };
    let length = |model: &Model| {
        column_lateral_buckling_length(model, &model.elements[0], model.steel_design_attrs.first())
    };
    for (id, end, reversed, joined) in [
        (0, 0, false, true),
        (0, 1, false, true),
        (1, 0, false, true),
        (1, 1, false, false),
        (1, 0, true, false),
        (1, 1, true, true),
    ] {
        let mut model = column_with_connected_girder();
        if reversed {
            model.elements[1].nodes.reverse();
        }
        let mut small = SectionShape::SteelH {
            height: 300.,
            width: 150.,
            web_thick: 6.5,
            flange_thick: 9.,
            root_r: Some(0.),
        }
        .to_section(SectionId(2), "H-300x150x6.5x9".into());
        small.frame_use = model.sections[id as usize].frame_use;
        let mut material = model.materials[0].clone();
        material.id = MaterialId(2);
        model.materials.push(material);
        small.material = Some(MaterialId(2));
        model.sections.push(small);
        confirm(&mut model);
        let assert_support = |model: &Model| {
            if joined {
                assert!(length(model)
                    .unwrap_err()
                    .contains("確認時から変わりました"));
            } else {
                assert_eq!(length(model), Ok(3500.));
            }
        };
        let mut ends = [None; 2];
        ends[end] = Some(SectionId(2));
        model.set_member_end_sections(ElemId(id), ends);
        model.validate_section_uses().unwrap();
        assert_support(&model);
        confirm(&mut model);
        assert_eq!(length(&model), Ok(3500.));
        for edit in [
            (|m: &mut Model| m.sections[2].shape = m.sections[0].shape.clone()) as fn(&mut Model),
            |m| m.sections[2].depth -= 50.,
            |m| m.sections[2].iy /= 2.,
            |m| m.sections[2].material = Some(MaterialId(0)),
            |m| m.materials[2].young /= 2.,
            |m| m.materials[2].shear = Some(30000.),
        ] {
            let mut changed = model.clone();
            edit(&mut changed);
            assert_support(&changed);
        }
    }
}

#[test]
fn changing_the_stiffness_of_a_directly_connected_girder_requires_reconfirmation() {
    use sepika_design_jp::steel::column_lateral_buckling_length;
    let model = column_with_connected_girder();
    let length = |model: &Model| {
        column_lateral_buckling_length(model, &model.elements[0], model.steel_design_attrs.first())
    };
    assert_eq!(length(&model), Ok(3500.0));
    for edit in [
        (|model: &mut Model| model.sections[1].area /= 2.0) as fn(&mut Model),
        |model| model.sections[1].as_y /= 2.0,
        |model| model.sections[1].as_z /= 2.0,
        |model| model.sections[1].iy /= 2.0,
        |model| model.sections[1].iz /= 2.0,
        |model| model.sections[1].j /= 2.0,
        |model| model.materials[1].young /= 2.0,
        |model| model.materials[1].shear = Some(30_000.0),
    ] {
        let mut edited = model.clone();
        edit(&mut edited);
        assert!(length(&edited)
            .unwrap_err()
            .contains("確認時から変わりました"));
    }
}

fn column_with_input_wall() -> Model {
    use sepika_core::ids::{ElemId, NodeId, SectionId};
    use sepika_core::model::{ElementKind, Section};
    let mut model = input::column(500.0, false);
    for (id, coord) in [
        (2, [3000.0, 0.0, 3000.0]),
        (3, [3000.0, 0.0, 1500.0]),
        (4, [0.0, 0.0, 1500.0]),
    ] {
        let mut node = model.nodes[1].clone();
        node.id = NodeId(id);
        node.coord = coord;
        model.nodes.push(node);
    }
    let mut plate = model.elements[0].clone();
    plate.id = ElemId(1);
    plate.kind = ElementKind::Wall;
    plate.nodes = [1, 2, 3, 4].into_iter().map(NodeId).collect();
    plate.section = Some(SectionId(1));
    plate.end_offsets_mm = [[0.0; 3]; 2];
    model.elements.push(plate);
    let mut plate_section = Section::zero(SectionId(1), "板".into());
    plate_section.thickness = Some(150.0);
    model.sections.push(plate_section);
    model.steel_design_attrs[0].column_lateral_buckling_end_supports =
        Some(model.column_end_supports(&model.elements[0]).unwrap());
    model
}

#[test]
fn a_directly_connected_input_plate_requires_reconfirmation_after_an_edit() {
    use sepika_design_jp::steel::column_lateral_buckling_length;
    let mut model = column_with_input_wall();
    let length = |model: &Model| {
        column_lateral_buckling_length(model, &model.elements[0], model.steel_design_attrs.first())
    };
    assert_eq!(length(&model), Ok(3500.0));
    model.sections[1].thickness = Some(100.0);
    assert!(length(&model)
        .unwrap_err()
        .contains("確認時から変わりました"));
    model.sections[1].thickness = Some(150.0);
    assert_eq!(length(&model), Ok(3500.0));
    model.elements.pop();
    assert!(length(&model)
        .unwrap_err()
        .contains("確認時から変わりました"));
}

fn assert_column_support(model: &Model, confirmed: bool) {
    let outcomes = checks(model, 215e6).unwrap();
    assert_eq!(outcomes.len(), 3);
    for outcome in outcomes {
        if confirmed {
            assert!(
                matches!(&outcome, CheckOutcome::Checked(result)
                if !result.ok() && result.detail.contains("横座屈長さ lb=3500 mm")),
                "{outcome:?}"
            );
        } else {
            assert!(
                matches!(&outcome, CheckOutcome::Skipped { reason }
                if reason.contains("再確認してください")),
                "{outcome:?}"
            );
        }
    }
}

#[test]
fn 接続大梁のスラブ取付きの変更後は実材端支持を再確認する() {
    use sepika_core::model::{PerimeterMode, SlabAttachment};
    let mut model = input::column(500., false);
    slab::connect_girder(&mut model);
    assert_column_support(&model, true);
    model.girder_slabs[0].perimeter = PerimeterMode::Off;
    assert_column_support(&model, true);
    for (sides, factor) in [
        (None, None),
        (Some(SlabAttachment::BothSides), Some(1.7)),
        (Some(SlabAttachment::OneSide), Some(1.6)),
        (Some(SlabAttachment::OneSide), None),
    ] {
        let mut edited = model.clone();
        edited.girder_slabs[0].sides = sides;
        edited.girder_slabs[0].bending_factor = factor;
        assert_column_support(&edited, false);
        edited.steel_design_attrs[0].column_lateral_buckling_end_supports =
            edited.column_end_supports(&edited.elements[0]);
        assert_column_support(&edited, true);
    }
    let original = model.girder_slabs.pop().unwrap();
    assert_column_support(&model, false);
    model.girder_slabs.push(original);
    assert_column_support(&model, true);
}

#[test]
fn 柱端を共有しない大梁と壁の変更は支持確認を維持する() {
    use sepika_core::ids::NodeId;
    use sepika_core::model::WallAttr;
    let mut girder = input::column(500., false);
    slab::connect_girder(&mut girder);
    let mut wall = column_with_input_wall();
    for model in [&mut girder, &mut wall] {
        let mut node = model.nodes[1].clone();
        node.id = NodeId(model.nodes.len() as u32);
        node.coord[0] += 10000.;
        model.elements[1].nodes[0] = node.id;
        model.nodes.push(node);
        model.steel_design_attrs[0].column_lateral_buckling_end_supports =
            model.column_end_supports(&model.elements[0]);
    }
    girder.girder_slabs.clear();
    assert_column_support(&girder, true);
    wall.wall_attrs.push(WallAttr {
        elem: wall.elements[1].id,
        opening_area: 0.,
        opening_weight: 0.,
        finish_intensity: 0.,
        slit: Default::default(),
        openings: vec![],
    });
    wall.wall_attrs[0].slit.column_face[0] = true;
    assert_column_support(&wall, true);
}

#[test]
fn 直接接続する入力壁の個別開口と耐震スリットの変更で実材端支持を再確認する() {
    use sepika_core::model::{WallAttr, WallOpening};
    let mut model = column_with_input_wall();
    model.wall_attrs.push(WallAttr {
        elem: model.elements[1].id,
        opening_area: 0.,
        opening_weight: 0.,
        finish_intensity: 0.,
        slit: Default::default(),
        openings: vec![WallOpening {
            width: 600.,
            height: 700.,
            offset: Some([300., 200.]),
            reinforcement: None,
        }],
    });
    assert_column_support(&model, false);
    model.steel_design_attrs[0].column_lateral_buckling_end_supports =
        model.column_end_supports(&model.elements[0]);
    model.wall_attrs[0].opening_weight = 500.;
    model.wall_attrs[0].opening_area = 150_000.;
    assert_column_support(&model, true);
    for edit in [
        (|a: &mut WallAttr| a.openings[0].width += 100.) as fn(&mut WallAttr),
        |a| a.openings[0].offset = Some([400., 200.]),
        |a| a.openings.clear(),
        |a| a.slit.column_face[0] = true,
        |a| a.slit.beam_face[1] = true,
    ] {
        let mut edited = model.clone();
        edit(&mut edited.wall_attrs[0]);
        assert_column_support(&edited, false);
    }
    model.wall_attrs[0].openings.clear();
    model.steel_design_attrs[0].column_lateral_buckling_end_supports =
        model.column_end_supports(&model.elements[0]);
    model.wall_attrs[0].opening_area = 200_000.;
    assert_column_support(&model, false);
}

#[test]
fn changing_the_stiffness_of_a_directly_connected_damper_requires_reconfirmation() {
    use sepika_core::ids::{ElemId, NodeId};
    use sepika_core::model::{DamperAttr, DamperProps, ElementKind};
    use sepika_design_jp::steel::column_lateral_buckling_length;

    let mut model = input::column(500.0, false);
    let mut other_node = model.nodes[1].clone();
    other_node.id = NodeId(2);
    other_node.coord[1] += 1000.0;
    model.nodes.push(other_node);
    let mut damper = model.elements[0].clone();
    damper.id = ElemId(1);
    damper.kind = ElementKind::Damper;
    damper.nodes = [NodeId(1), NodeId(2)].into_iter().collect();
    damper.section = None;
    damper.end_offsets_mm = [[0.0; 3]; 2];
    model.elements.push(damper);
    model.damper_attrs.push(DamperAttr {
        elem: ElemId(1),
        props: DamperProps::default(),
    });
    model.steel_design_attrs[0].column_lateral_buckling_end_supports =
        Some(model.column_end_supports(&model.elements[0]).unwrap());
    let length = |model: &Model| {
        column_lateral_buckling_length(model, &model.elements[0], model.steel_design_attrs.first())
    };
    assert_eq!(length(&model), Ok(3500.0));
    model.damper_attrs[0].props.kd *= 0.5;
    assert!(length(&model)
        .unwrap_err()
        .contains("実材端の条件が確認時から変わりました"));
}

#[test]
fn nonfinite_end_offset_is_rejected_even_with_confirmed_supports() {
    let mut model = input::column(500.0, true);
    model.elements[0].end_offsets_mm[1][2] = f64::NAN;
    let reason = checks(&model, 215e6).unwrap_err();
    assert!(reason.contains("j端のXYZ偏心が非有限"), "{reason}");
}
