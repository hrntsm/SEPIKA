use super::*;
use crate::dof::Dof6Mask;
use crate::model::MaterialCategory;

fn member_end_section_model() -> Model {
    use crate::section_shape::*;
    let mut model = two_node_model(&[
        [0.; 3],
        [6000., 0., 0.],
        [0., 0., 3500.],
        [6000., 0., 3500.],
    ]);
    for id in 0..3 {
        let mut section = SectionShape::RcBeamRect {
            b: 400.,
            d: 650.,
            rebar: RcBeamRebar {
                main_dia: RebarSize::DiameterMm(22.),
                top: vec![3 + id],
                bottom: vec![3],
                cover: 40.,
                stirrup: BeamStirrup {
                    dia: RebarSize::DiameterMm(10.),
                    pitch: 150.,
                    legs: 2,
                },
            },
        }
        .to_section(SectionId(id), format!("G{id}"));
        section.frame_use = Some(FrameSectionUse::Girder);
        model.sections.push(section);
    }
    let mut column = SectionShape::SteelPipe {
        outer_dia: 400.,
        thick: 12.,
    }
    .to_section(SectionId(3), "C1".into());
    column.frame_use = Some(FrameSectionUse::Column);
    model.sections.push(column);
    for (id, i, j, section) in [(0, 2, 3, 0), (1, 0, 1, 0), (2, 0, 2, 3), (3, 1, 3, 3)] {
        push_element_beam(&mut model, id, i, j);
        model.elements[id as usize].section = Some(SectionId(section));
    }
    model
}

#[test]
fn member_end_sections_exclude_stepped_foundation_girders_even_above_the_lowest_node() {
    use crate::dof::Dof;
    let mut model = member_end_section_model();
    let mut lower_node = model.nodes[0].clone();
    lower_node.id = NodeId(4);
    lower_node.coord[2] = -1000.;
    model.nodes.push(lower_node);
    model.elements[2].nodes.reverse();
    model.set_member_end_sections(ElemId(1), [Some(SectionId(1)), Some(SectionId(2))]);
    let foundation = model.elements[1].clone();
    let mut spring = [0.; 6];
    spring[Dof::Uz as usize] = 25_000.;
    for condition in 0..4 {
        let mut stepped = model.clone();
        match condition {
            0 => stepped.nodes[0].restraint.set_fixed(Dof::Uz),
            1 => stepped.nodes[1].support_spring = Some(spring),
            2 => {
                stepped.stories.push(Story::new(
                    StoryId(0),
                    "基部".into(),
                    Some(-1000.),
                    Some(0.),
                ));
                for node in &mut stepped.nodes[..2] {
                    node.story = Some(StoryId(0));
                }
            }
            _ => stepped
                .stories
                .push(Story::new(StoryId(0), "基部".into(), Some(0.), Some(0.))),
        }
        assert!(
            !stepped.is_general_rc_girder(&foundation),
            "条件 {condition}"
        );
        let adjacency = crate::adjacency::NodeAdjacency::primary_frame(&stepped);
        assert_eq!(
            crate::face_distance::rc_girder_faces_mm(&stepped, &foundation, &adjacency),
            None
        );
    }
}

#[test]
fn member_end_sections_allow_first_registered_floor_when_foundations_have_no_story() {
    let mut model = member_end_section_model();
    model
        .stories
        .push(Story::new(StoryId(0), "1F".into(), Some(3500.), Some(0.)));
    model.elements[3].nodes.reverse();
    for node in &mut model.nodes[2..] {
        node.story = Some(StoryId(0));
    }
    assert!(model.is_general_rc_girder(&model.elements[0]));
    assert!(!model.is_general_rc_girder(&model.elements[1]));
}

#[test]
fn member_end_sections_preserve_positions_and_model_identity() {
    use MemberPosition::*;
    let mut model = member_end_section_model();
    let before = model.clone();
    let elem = &before.elements[0];
    assert!(model.is_general_rc_girder(elem));
    assert!(!model.is_general_rc_girder(&before.elements[1]));
    model.set_member_end_sections(elem.id, [Some(SectionId(1)), None]);
    assert!(!model.eq_ignoring_dofmap(&before));
    assert!(model.has_member_end_sections(elem));
    assert_eq!(
        model.member_section_at_node(elem, NodeId(2)).unwrap().id,
        SectionId(1)
    );
    assert_eq!(
        model.member_section_at_node(elem, NodeId(3)).unwrap().id,
        SectionId(0)
    );
    assert!(model.member_section_at_node(elem, NodeId(1)).is_none());
    assert_eq!(
        model.member_at_position(elem, J).section,
        Some(SectionId(0))
    );
    model.set_member_end_sections(elem.id, [Some(SectionId(1)), Some(SectionId(2))]);
    model.validate_section_uses().unwrap();
    for (position, expected) in [
        (MemberPosition::end(0), 1),
        (Center, 0),
        (MemberPosition::end(1), 2),
    ] {
        assert_eq!(
            model.member_section_at(elem, position).unwrap().id,
            SectionId(expected)
        );
        assert_eq!(
            model.member_at_position(elem, position).section,
            Some(SectionId(expected))
        );
    }
    model.set_member_end_sections(elem.id, [None; 2]);
    assert!(model.eq_ignoring_dofmap(&before));
    model.elements.pop();
    assert!(
        !model.is_general_rc_girder(elem),
        "片持ちには自動仮定を適用しない"
    );
}

#[test]
fn member_end_sections_validate_cutoff_lengths_and_restore_side_order() {
    let mut model = member_end_section_model();
    let id = ElemId(0);
    let before = model.clone();
    let lengths = [
        [Some(1800.), None],
        [Some(1650.), Some(1700.)],
        [None, Some(2200.)],
    ];
    model.set_rc_girder_cutoff_lengths(id, lengths);
    assert!(!model.eq_ignoring_dofmap(&before));
    model.validate_section_uses().unwrap();
    let attrs = model.take_elem_attrs(id);
    assert!(model.eq_ignoring_dofmap(&before));
    model.restore_elem_attrs(id, attrs);
    assert_eq!(model.rc_girder_cutoff_lengths(id), lengths);
    for value in [0., -30., f64::NAN, f64::INFINITY] {
        let mut invalid = lengths;
        invalid[2][0] = Some(value);
        assert!(model
            .validate_rc_girder_cutoff_lengths(id, invalid)
            .is_err());
    }
    assert!(model
        .validate_rc_column_cutoff_lengths(id, [Some(800.), None])
        .is_err());
    model.set_rc_girder_cutoff_lengths(id, [[None; 2]; 3]);
    assert!(model.eq_ignoring_dofmap(&before));
}

#[test]
fn member_end_sections_validate_references_and_section_updates() {
    use crate::section_shape::SectionShape;
    let mut model = member_end_section_model();
    let elem = ElemId(0);
    model.set_member_end_sections(elem, [Some(SectionId(1)), None]);
    assert!(model
        .validate_member_end_sections(elem, [Some(SectionId(3)), None])
        .is_err());
    let mut steel = model.sections[3].clone();
    steel.frame_use = Some(FrameSectionUse::Girder);
    steel.id = SectionId(1);
    assert!(model.validate_section_update(&steel).is_err());
    let mut wider = model.sections[1].clone();
    if let Some(SectionShape::RcBeamRect { b, .. }) = &mut wider.shape {
        *b = 450.;
    }
    assert!(model.validate_section_update(&wider).is_err());
    let mut supplied = model.sections[1].clone();
    supplied.depth = 680.;
    assert!(model.validate_section_update(&supplied).is_err());
    let mut center = model.sections[0].clone();
    center.rebar_material = Some(MaterialId(0));
    assert!(model.validate_section_update(&center).is_err());
    model.member_end_sections.push(model.member_end_sections[0]);
    assert!(model.validate_section_uses().is_err());
    model.member_end_sections.pop();
    model.set_member_end_sections(elem, [None, Some(SectionId(50))]);
    assert!(model
        .member_section_at(&model.elements[0], MemberPosition::J)
        .is_none());
    assert!(model.validate_reference_ids().is_err());
    model.set_member_end_sections(elem, [None; 2]);
    model.set_member_end_sections(ElemId(33), [None, Some(SectionId(1))]);
    assert!(model.validate_member_end_section_refs().is_err());
}

#[test]
fn member_end_sections_follow_element_and_section_id_changes() {
    let mut model = member_end_section_model();
    model.set_member_end_sections(ElemId(0), [Some(SectionId(1)), Some(SectionId(2))]);
    model.visit_elem_ids(|id| id.0 += 10);
    model.visit_section_ids(|id| id.0 += 20);
    assert_eq!(
        model.member_end_sections(ElemId(10)),
        [Some(SectionId(21)), Some(SectionId(22))]
    );
    assert_eq!(model.elements[0].section, Some(SectionId(20)));
    model.validate_section_uses().unwrap();
}

#[test]
fn element_section_uses_canonical_id_then_first_matching_id() {
    let mut model = two_node_model(&[[0.; 3], [1000., 0., 0.]]);
    push_element_beam(&mut model, 0, 0, 1);
    for (ids, reference, expected) in [
        (vec![0], Some(0), Some(0)),
        (vec![7], Some(7), Some(0)),
        (vec![1, 9], Some(1), Some(0)),
        (vec![1, 1], Some(1), Some(1)),
        (vec![7, 7], Some(7), Some(0)),
        (vec![0], Some(7), None),
        (vec![0], None, None),
    ] {
        model.sections = ids
            .iter()
            .enumerate()
            .map(|(i, id)| Section::zero(SectionId(*id), format!("断面{i}")))
            .collect();
        model.elements[0].section = reference.map(SectionId);
        assert_eq!(
            model
                .element_section(&model.elements[0])
                .map(|section| section.name.as_str()),
            expected.map(|i| model.sections[i].name.as_str())
        );
    }
}

#[test]
fn secondary_purpose_selects_canonical_then_first_fallback_section_without_wrong_slot_rejection() {
    use crate::section_shape::*;
    let rc = SectionShape::RcBeamRect {
        b: 300.,
        d: 500.,
        rebar: RcBeamRebar {
            main_dia: crate::section_shape::RebarSize::DiameterMm(22.),
            top: vec![3],
            bottom: vec![4],
            cover: 40.,
            stirrup: BeamStirrup {
                dia: crate::section_shape::RebarSize::DiameterMm(10.),
                pitch: 150.,
                legs: 2,
            },
        },
    };
    for (id, rc_first, rejected) in [
        (1, true, false),
        (1, false, true),
        (7, true, true),
        (7, false, false),
    ] {
        let mut typed = rc.to_section(SectionId(id), "RC梁".into());
        typed.frame_use = Some(FrameSectionUse::Beam);
        let numeric = Section {
            frame_use: Some(FrameSectionUse::Post),
            ..Section::zero(SectionId(id), "直接入力".into())
        };
        let mut model = Model {
            sections: if rc_first {
                vec![typed, numeric]
            } else {
                vec![numeric, typed]
            },
            ..Default::default()
        };
        let mut member = test_secondary(SecondaryMemberKind::Post, 674, "間柱");
        member.section = Some(SectionId(id));
        model.unassigned_posts.push(member);
        let result = model.validate_secondary_section_usage();
        assert_eq!(result.is_err(), rejected);
        if let Err(error) = result {
            assert!(error.to_string().contains("SecondaryMemberId(674)"));
            assert!(error.to_string().contains("RC 梁用断面"));
        }
    }
    let mut model = Model {
        sections: vec![
            Section {
                frame_use: Some(FrameSectionUse::Post),
                ..Section::zero(SectionId(1), "直接入力".into())
            },
            rc.to_section(SectionId(9), "無関係なRC梁".into()),
        ],
        ..Default::default()
    };
    let mut member = test_secondary(SecondaryMemberKind::Post, 674, "間柱");
    member.section = Some(SectionId(1));
    model.unassigned_posts.push(member);
    assert!(model.validate_secondary_section_usage().is_ok());
    assert!(model.validate_reference_ids().is_err());
}

/// 形状を持たない二次部材（生座標は原点）。ID・種別の検証用。
fn test_secondary(kind: SecondaryMemberKind, id: u32, name: &str) -> SecondaryMember {
    SecondaryMember {
        display_local_axis: None,
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        gravity_end_shares: None,
        post_distances: None,
        lateral_bracing_exclusions: None,
        id: SecondaryMemberId(id),
        kind,
        ends: SecondaryMemberEnds::Detached([[0.0; 3], [1000.0, 0.0, 0.0]]),
        section: None,
        name: name.into(),
    }
}

#[test]
fn test_validate_node_index_mismatch() {
    let mut model = two_node_model(&[[0.0; 3], [1.0; 3]]);
    model.validate().unwrap();
    for id in [0, 5] {
        model.nodes[1].id = NodeId(id);
        assert_eq!(
            model.validate().unwrap_err(),
            crate::error::CoreError::IndexMismatch(format!("nodes[1] has NodeId({id})"))
        );
    }
}

#[test]
fn test_validate_dangling_elem_node() {
    let model = Model {
        nodes: vec![Node {
            id: NodeId(0),
            coord: [0.0; 3],
            restraint: Dof6Mask::FREE,
            mass: None,
            story: None,
            support_spring: None,
        }],
        elements: vec![ElementData {
            id: ElemId(0),
            kind: ElementKind::Beam,
            nodes: smallvec::smallvec![NodeId(0), NodeId(5)],
            section: None,
            local_axis: LocalAxis {
                ref_vector: [1.0, 0.0, 0.0],
            },
            end_cond: [EndCondition::Fixed, EndCondition::Fixed],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        }],
        ..Default::default()
    };
    assert!(model.validate().is_err());
}

#[test]
fn test_validate_dangling_slab_boundary() {
    use crate::model::FloorRegion;
    let model = Model {
        nodes: vec![Node {
            id: NodeId(0),
            coord: [0.0; 3],
            restraint: Dof6Mask::FREE,
            mass: None,
            story: None,
            support_spring: None,
        }],
        floor_regions: vec![FloorRegion {
            id: FloorRegionId(0),
            name: String::new(),
            boundary: vec![NodeId(0), NodeId(5)],
            secondary_beams: vec![],
            slab_ids: vec![],
        }],
        ..Default::default()
    };
    assert!(
        model.validate().is_err(),
        "存在しない節点を参照する床領域の境界は検出されるはず"
    );
}

#[test]
fn test_validate_secondary_member_kind_matches_region() {
    for (floor, required, wrong) in [
        (true, SecondaryMemberKind::Beam, SecondaryMemberKind::Post),
        (false, SecondaryMemberKind::Post, SecondaryMemberKind::Beam),
    ] {
        let mut model = Model::default();
        let member = test_secondary(required, 0, "secondary");
        if floor {
            model.floor_regions.push(FloorRegion {
                id: FloorRegionId(0),
                name: String::new(),
                boundary: vec![],
                secondary_beams: vec![member],
                slab_ids: vec![],
            });
        } else {
            model.wall_regions.push(WallRegion {
                id: WallRegionId(0),
                name: String::new(),
                boundary: vec![],
                posts: vec![member],
                wall_plate_ids: vec![],
            });
        }
        assert!(model.validate().is_ok());
        if floor {
            model.floor_regions[0].secondary_beams[0].kind = wrong;
        } else {
            model.wall_regions[0].posts[0].kind = wrong;
        }
        assert!(
            matches!(model.validate(), Err(crate::error::CoreError::InvalidInput(reason))
                if reason.contains("SecondaryMemberId(0)")
                    && reason.contains(&format!("格納先「{}」", required.section_use().label()))),
            "floor={floor}"
        );
    }
}

#[test]
fn test_validate_rejects_duplicate_secondary_member_ids() {
    let sm = test_secondary(SecondaryMemberKind::Beam, 0, "J");
    let model = Model {
        floor_regions: vec![
            FloorRegion {
                id: FloorRegionId(0),
                name: String::new(),
                boundary: vec![],
                secondary_beams: vec![sm.clone()],
                slab_ids: vec![],
            },
            FloorRegion {
                id: FloorRegionId(1),
                name: String::new(),
                boundary: vec![],
                secondary_beams: vec![sm],
                slab_ids: vec![],
            },
        ],
        ..two_node_model(&[[0.0; 3], [1000.0, 0.0, 0.0]])
    };
    assert!(
        matches!(model.validate(), Err(crate::error::CoreError::DanglingRef(reason))
            if reason.contains("二次部材の安定 ID が重複") && reason.contains("SecondaryMemberId(0)"))
    );
}

#[test]
fn secondary_assignments_reject_missing_or_mismatched_use() {
    for kind in [SecondaryMemberKind::Beam, SecondaryMemberKind::Post] {
        let mut model = Model::default();
        let section_id = SectionId(0);
        model.sections.push(Section::zero(section_id, "S".into()));
        let mut member = test_secondary(kind, 0, "二次");
        member.section = Some(section_id);
        match kind {
            SecondaryMemberKind::Beam => model.unassigned_beams.push(member),
            SecondaryMemberKind::Post => model.unassigned_posts.push(member),
        }
        assert!(model
            .validate()
            .unwrap_err()
            .to_string()
            .contains("用途が未指定"));
        model.sections[0].frame_use = Some(FrameSectionUse::Brace);
        assert!(model
            .validate()
            .unwrap_err()
            .to_string()
            .contains("一致しません"));
        model.sections[0].frame_use = Some(kind.section_use());
        assert!(model.validate().is_ok());
    }
}

#[test]
fn test_shear_modulus_uses_override_standard_steel_value_or_elastic_constants() {
    let mut mat = Material {
        concrete_class: Default::default(),
        id: MaterialId(0),
        approved_rebar: Default::default(),
        strength_factor: None,
        name: "Test".to_string(),
        category: MaterialCategory::Steel,
        young: 205000.0,
        poisson: 0.3,
        density: 0.0,
        shear: None,
        fc: None,
        fy: None,
    };
    for (category, young, poisson, shear, expected) in [
        (
            MaterialCategory::Steel,
            205_000.0,
            0.3,
            Some(80_000.0),
            80_000.0,
        ),
        (MaterialCategory::Steel, 205_000.0, 0.3, None, 79_000.0),
        (MaterialCategory::Steel, 208_000.0, 0.3, None, 80_000.0),
        (MaterialCategory::Steel, 205_000.0, 0.25, None, 82_000.0),
        (MaterialCategory::Concrete, 30_000.0, 0.2, None, 12_500.0),
    ] {
        mat.category = category;
        mat.young = young;
        mat.poisson = poisson;
        mat.shear = shear;
        assert!((mat.shear_modulus() - expected).abs() < 1e-9, "{mat:?}");
    }
}

#[test]
fn test_material_serde_defaults_concrete_class() {
    let json = r#"{
            "id": 0,
            "name": "FC24",
            "category": "Concrete",
            "young": 23000.0,
            "poisson": 0.2,
            "density": 2.4e-9,
            "fc": 24.0
        }"#;
    let mat: Material = serde_json::from_str(json).unwrap();
    assert_eq!(mat.concrete_class, crate::units::ConcreteClass::Normal);
    assert_eq!(mat.category, MaterialCategory::Concrete);
    assert_eq!(mat.fc, Some(24.0));

    let without_category = r#"{
            "id": 0,
            "name": "FC24",
            "young": 23000.0,
            "poisson": 0.2,
            "density": 2.4e-9,
            "fc": 24.0
        }"#;
    assert!(serde_json::from_str::<Material>(without_category).is_err());

    let mat2 = Material {
        concrete_class: crate::units::ConcreteClass::Lightweight1,
        ..mat
    };
    let s = serde_json::to_string(&mat2).unwrap();
    let back: Material = serde_json::from_str(&s).unwrap();
    assert_eq!(
        back.concrete_class,
        crate::units::ConcreteClass::Lightweight1
    );
}

#[test]
fn test_wall_attr_total_opening_area_prefers_openings() {
    let mut attr = WallAttr {
        elem: ElemId(0),
        opening_area: 999.0,
        opening_weight: 0.0,
        slit: Default::default(),
        finish_intensity: 0.0,
        openings: vec![
            WallOpening {
                reinforcement: None,
                width: 1000.0,
                height: 2000.0,
                offset: None,
            },
            WallOpening {
                reinforcement: None,
                width: 500.0,
                height: 800.0,
                offset: Some([3000.0, 500.0]),
            },
        ],
    };
    assert!((attr.total_opening_area() - (2.0e6 + 4.0e5)).abs() < 1e-9);
    assert_eq!(
        attr.opening_dims(),
        Some(vec![(1000.0, 2000.0), (500.0, 800.0)])
    );

    attr.openings.clear();
    assert!((attr.total_opening_area() - 999.0).abs() < 1e-9);
    assert_eq!(attr.opening_dims(), None);

    attr.openings.push(WallOpening {
        reinforcement: None,
        width: 0.0,
        height: 1000.0,
        offset: None,
    });
    assert_eq!(attr.opening_dims(), None);
    assert_eq!(attr.total_opening_area(), 0.0);
}

#[test]
fn test_wall_attr_serde_optional_fields_default() {
    let json = r#"{"elem":3,"opening_area":1200.0}"#;
    let attr: WallAttr = serde_json::from_str(json).unwrap();
    assert_eq!(attr.elem, ElemId(3));
    assert!(attr.openings.is_empty());
    assert!((attr.total_opening_area() - 1200.0).abs() < 1e-9);
    assert!(!attr.slit.any());
}

#[test]
fn test_wall_attr_slit_deserializes() {
    let json = r#"{"elem":3,"slit":{"column_face":[true,false],"beam_face":[false,true]}}"#;
    let attr: WallAttr = serde_json::from_str(json).unwrap();
    assert_eq!(attr.slit.column_face, [true, false]);
    assert_eq!(attr.slit.beam_face, [false, true]);
    assert!(attr.slit.any());
    assert!(!attr.slit.both_beam_faces());
}

#[test]
fn test_slit_expresses_three_side_and_full() {
    let three_side = WallSlit {
        column_face: [true, true],
        beam_face: [true, false],
    };
    assert!(three_side.any());
    assert!(!three_side.both_beam_faces());

    let full = WallSlit {
        column_face: [true, true],
        beam_face: [true, true],
    };
    assert!(full.both_beam_faces());
}

#[test]
fn element_input_defaults_absent_method_and_roundtrips_explicit_choices() {
    let json = r#"{
            "id": 0,
            "kind": "Beam",
            "nodes": [0, 1],
            "section": null,
            "material": null,
            "local_axis": { "ref_vector": [1.0, 0.0, 0.0] },
            "end_cond": ["Fixed", "Fixed"],
            "end_offsets_mm": [[0,0,0],[0,0,0]]
        }"#;
    let elem: ElementData = serde_json::from_str(json).unwrap();
    assert_eq!(elem.force_regime, ForceRegime::ByRole);
    assert_eq!(elem.plastic_zone, None);
    assert_eq!(elem.rigid_zone, RigidZone::default());
    for (value, method) in [
        ("Fiber", ForceRegime::Fiber),
        ("ConcentratedSpring", ForceRegime::ConcentratedSpring),
    ] {
        let mut input: serde_json::Value = serde_json::from_str(json).unwrap();
        input["force_regime"] = value.into();
        let explicit: ElementData = serde_json::from_value(input).unwrap();
        assert_eq!(explicit.force_regime, method);
        assert_eq!(
            serde_json::to_value(&explicit).unwrap()["force_regime"],
            value
        );
    }
}

#[test]
fn test_load_case_kind_is_long_term() {
    assert!(LoadCaseKind::Dead.is_long_term());
    assert!(LoadCaseKind::Live.is_long_term());
    assert!(LoadCaseKind::Snow.is_long_term());
    assert!(LoadCaseKind::Other.is_long_term());
    assert!(!LoadCaseKind::LiveSeismic.is_long_term());
    assert!(!LoadCaseKind::Wind.is_long_term());
    assert!(!LoadCaseKind::Seismic.is_long_term());
}

#[test]
fn test_model_optional_fields_default_when_missing() {
    let json = r#"{
            "nodes": [], "elements": [], "sections": [], "materials": [],
            "stories": [], "floor_regions": [], "constraints": [], "load_cases": [],
            "combinations": []
        }"#;
    let model: Model = serde_json::from_str(json).unwrap();
    assert!(!model.stress_cfg.no_long_axial_brace);
    assert!(!model.stress_cfg.no_long_axial_column);
    assert_eq!(model.stress_cfg, Model::default().stress_cfg);
    assert!(model.damper_defs.is_empty());
}

#[test]
fn test_node_support_spring_default_missing_field() {
    let json = r#"{
            "id": 0,
            "coord": [0.0, 0.0, 0.0],
            "restraint": 0,
            "mass": null,
            "story": null
        }"#;
    let node: Node = serde_json::from_str(json).unwrap();
    assert_eq!(node.support_spring, None);
}

#[test]
fn test_damper_props_relief_default_missing_field() {
    let json = r#"{
            "kind": "Maxwell",
            "kd": 100000.0,
            "c0": 1000.0,
            "alpha": 1.0
        }"#;
    let props: DamperProps = serde_json::from_str(json).unwrap();
    assert_eq!(props.relief_velocity, None);
    assert_eq!(props.c2_ratio, None);
    assert_eq!(props.qy, DamperProps::default().qy);
    assert_eq!(props.k2_ratio, DamperProps::default().k2_ratio);
}

#[test]
fn test_default_member_hysteresis_table() {
    assert_eq!(default_member_hysteresis(true), HysteresisModel::Takeda);
    assert_eq!(default_member_hysteresis(false), HysteresisModel::Standard);
}

#[test]
fn test_set_member_hysteresis_roundtrip() {
    let mut model = Model::default();
    let e = ElemId(3);
    assert_eq!(model.member_hysteresis(e), None);
    let old = model.set_member_hysteresis(e, HysteresisModel::OriginOriented);
    assert_eq!(old, None);
    assert_eq!(
        model.member_hysteresis(e),
        Some(HysteresisModel::OriginOriented)
    );
    let old = model.set_member_hysteresis(e, HysteresisModel::Takeda);
    assert_eq!(old, Some(HysteresisModel::OriginOriented));
    let old = model.set_member_hysteresis(e, HysteresisModel::Auto);
    assert_eq!(old, Some(HysteresisModel::Takeda));
    assert_eq!(model.member_hysteresis(e), None);
    assert!(model.member_hysteresis_attrs.is_empty());
}

#[test]
fn time_history_defaults_independently_for_steel_nm_end_springs() {
    use crate::section_shape::SectionShape;
    use HysteresisModel::{Auto, Standard, SteelBuckling};

    let mut model = two_node_model(&[[0.; 3], [1000., 0., 0.]]);
    push_element_beam(&mut model, 0, 0, 1);
    let id = ElemId(0);
    model.elements[0].section = Some(SectionId(0));
    model.elements[0].force_regime = ForceRegime::ConcentratedSpring;
    model.materials.push(Material {
        id: MaterialId(0),
        name: "SN400B".into(),
        category: MaterialCategory::Steel,
        young: 205_000.,
        poisson: 0.3,
        density: 7.85e-9,
        shear: None,
        fc: None,
        fy: Some(235.),
        concrete_class: Default::default(),
        approved_rebar: Default::default(),
        strength_factor: None,
    });
    for (shape, independent_time_history) in [
        (
            SectionShape::SteelH {
                height: 400.,
                width: 200.,
                web_thick: 8.,
                flange_thick: 13.,
                root_r: Some(13.),
            },
            true,
        ),
        (
            SectionShape::SteelBox {
                height: 400.,
                width: 300.,
                thick: 12.,
                horizontal_thick: 12.,
                corner_r: Some(24.),
            },
            true,
        ),
        (
            SectionShape::SteelPipe {
                outer_dia: 350.,
                thick: 12.,
            },
            true,
        ),
        (SectionShape::SteelRoundBar { dia: 350. }, false),
    ] {
        let mut section = shape.to_section(SectionId(0), "鋼材端ばね".into());
        section.material = Some(MaterialId(0));
        section.frame_use = Some(FrameSectionUse::Column);
        model.sections = vec![section];
        model.set_member_hysteresis(id, SteelBuckling);
        model.set_member_hysteresis_th(id, None);
        let inherited = (!independent_time_history).then_some(SteelBuckling);
        assert_eq!(model.member_hysteresis_th(id), inherited, "{shape:?}");
        for explicit in [Standard, SteelBuckling, Auto] {
            model.set_member_hysteresis_th(id, Some(explicit));
            assert_eq!(
                model.member_hysteresis_th(id),
                (!independent_time_history).then_some(explicit)
            );
            assert_eq!(model.member_hysteresis_th_raw(id), Some(explicit));
        }
        model.set_member_hysteresis_th(id, None);

        model.elements[0].force_regime = ForceRegime::Fiber;
        assert_eq!(model.member_hysteresis_th(id), Some(SteelBuckling));
        model.elements[0].force_regime = ForceRegime::ConcentratedSpring;
    }
}

#[test]
fn test_default_load_cases_and_model() {
    let cases = default_load_cases();
    let names: Vec<&str> = cases.iter().map(|c| c.name.as_str()).collect();
    assert_eq!(
        names,
        vec![
            DL_CASE_NAME,
            LL_FRAME_CASE_NAME,
            LL_SEISMIC_CASE_NAME,
            EX_CASE_NAME,
            EY_CASE_NAME
        ]
    );
    let kinds: Vec<LoadCaseKind> = cases.iter().map(|c| c.kind).collect();
    assert_eq!(
        kinds,
        vec![
            LoadCaseKind::Dead,
            LoadCaseKind::Live,
            LoadCaseKind::LiveSeismic,
            LoadCaseKind::Seismic,
            LoadCaseKind::Seismic
        ]
    );
    for (i, c) in cases.iter().enumerate() {
        assert_eq!(c.id.index(), i);
        assert!(c.nodal.is_empty() && c.member.is_empty());
    }
    let model = Model::with_default_load_cases();
    assert!(model.validate().is_ok());
    assert_eq!(model.load_cases.len(), 5);
    assert_eq!(model.combinations, default_combinations());
}

#[test]
fn test_default_combinations_include_gravity_and_both_seismic_signs_per_axis() {
    let combos = default_combinations();
    let names: Vec<&str> = combos.iter().map(|c| c.name.as_str()).collect();
    assert_eq!(
        names,
        vec![
            "DL + LL",
            "DL + LL + EX",
            "DL + LL - EX",
            "DL + LL + EY",
            "DL + LL - EY"
        ]
    );
    assert_eq!(
        combos[0].terms,
        vec![(LoadCaseId(0), 1.0), (LoadCaseId(1), 1.0)]
    );
    assert_eq!(
        combos[1].terms,
        vec![
            (LoadCaseId(0), 1.0),
            (LoadCaseId(1), 1.0),
            (LoadCaseId(3), 1.0)
        ]
    );
    assert_eq!(
        combos[2].terms,
        vec![
            (LoadCaseId(0), 1.0),
            (LoadCaseId(1), 1.0),
            (LoadCaseId(3), -1.0)
        ]
    );
    assert_eq!(
        combos[3].terms,
        vec![
            (LoadCaseId(0), 1.0),
            (LoadCaseId(1), 1.0),
            (LoadCaseId(4), 1.0)
        ]
    );
    assert_eq!(
        combos[4].terms,
        vec![
            (LoadCaseId(0), 1.0),
            (LoadCaseId(1), 1.0),
            (LoadCaseId(4), -1.0)
        ]
    );
    let cases = default_load_cases();
    assert_eq!(cases[0].name, DL_CASE_NAME);
    assert_eq!(cases[1].name, LL_FRAME_CASE_NAME);
    assert_eq!(cases[3].name, EX_CASE_NAME);
    assert_eq!(cases[4].name, EY_CASE_NAME);
}

#[test]
fn test_requires_section_and_material_covers_line_and_area_elements() {
    for kind in [ElementKind::Beam, ElementKind::Brace, ElementKind::Wall] {
        assert!(
            kind.requires_section_and_material(),
            "{kind:?} は断面・材料から剛性を作る"
        );
    }
}

#[test]
fn test_requires_section_and_material_excludes_property_driven_elements() {
    for kind in [
        ElementKind::PanelZone,
        ElementKind::NodalSpring,
        ElementKind::Damper,
    ] {
        assert!(
            !kind.requires_section_and_material(),
            "{kind:?} は専用の特性値から剛性を作るため断面・材料を持たない"
        );
    }
}

fn named_section(id: u32, name: &str, floor: Option<&str>) -> Section {
    Section {
        floor: floor.map(str::to_string),
        area: 1.0e4,
        iy: 1.0e8,
        iz: 1.0e8,
        j: 1.0e8,
        depth: 300.0,
        width: 300.0,
        material: Some(MaterialId(0)),
        ..Section::zero(SectionId(id), name.into())
    }
}

#[test]
fn test_section_key_pairs_name_and_floor() {
    let a = named_section(0, "C1", Some("1"));
    let b = named_section(1, "C1", Some("2"));
    let c = named_section(2, "C1", None);
    assert_ne!(a.key(), b.key(), "階が違えば別のキー");
    assert_ne!(a.key(), c.key(), "階の有無も区別する");
    assert_eq!(a.key(), ("C1", Some("1")));
    assert_eq!(c.key(), ("C1", None));
}

#[test]
fn test_section_label_appends_story_only_when_present() {
    assert_eq!(named_section(0, "C1", Some("2")).display_name(), "C1 (2)");
    assert_eq!(named_section(0, "C1", None).display_name(), "C1");
}

#[test]
fn test_section_key_taken_skips_self() {
    let sections = vec![
        named_section(0, "C1", Some("1")),
        named_section(1, "C1", Some("2")),
    ];
    assert!(section_key_taken(&sections, ("C1", Some("1")), None));
    assert!(
        !section_key_taken(&sections, ("C1", Some("1")), Some(0)),
        "自分自身は衝突扱いにしない"
    );
    assert!(
        section_key_taken(&sections, ("C1", Some("1")), Some(1)),
        "他の断面との衝突は検出する"
    );
    assert!(!section_key_taken(&sections, ("C1", Some("3")), None));
    assert!(!section_key_taken(&sections, ("C1", None), None));
}

/// 標高 `z` の節点を並べ、階を `levels` で定義したモデル。
fn make_story_model(zs: &[f64], levels: &[(&str, f64)]) -> Model {
    let nodes: Vec<Node> = zs
        .iter()
        .enumerate()
        .map(|(i, &z)| Node {
            id: NodeId(i as u32),
            coord: [0.0, 0.0, z],
            restraint: Dof6Mask::FREE,
            mass: None,
            story: None,
            support_spring: None,
        })
        .collect();
    let stories: Vec<Story> = levels
        .iter()
        .enumerate()
        .map(|(i, &(name, elevation))| {
            Story::new(StoryId(i as u32), name.into(), Some(elevation), Some(0.0))
        })
        .collect();
    Model {
        nodes,
        stories,
        ..Default::default()
    }
}

#[test]
fn test_story_spans_are_half_open_intervals_above_base() {
    let m = make_story_model(
        &[0.0, 4000.0, 7500.0],
        &[("1F", 0.0), ("2F", 4000.0), ("3F", 7500.0)],
    );
    assert_eq!(m.base_elevation(), 0.0);
    assert_eq!(
        m.story_spans(),
        vec![(0.0, 0.0), (0.0, 4000.0), (4000.0, 7500.0)]
    );

    let spans = m.story_spans();
    assert_eq!(
        m.story_at(&spans, 0.0),
        Some(StoryId(0)),
        "基部の節点は基部の階に属する"
    );
    assert_eq!(
        m.story_at(&spans, 4000.0),
        Some(StoryId(1)),
        "床レベルは当該階"
    );
    assert_eq!(m.story_at(&spans, 7500.0), Some(StoryId(2)));
    assert_eq!(m.story_at(&spans, 9000.0), None, "最上階より上は属さない");
    assert_eq!(m.story_at(&spans, -100.0), None, "基部より下は属さない");
}

#[test]
fn test_lowest_span_starts_at_base_when_invariant_not_yet_established() {
    let m = make_story_model(&[0.0, 4000.0, 7500.0], &[("2F", 4000.0), ("3F", 7500.0)]);
    assert_eq!(m.base_elevation(), 0.0);
    assert_eq!(
        m.story_spans(),
        vec![(0.0, 4000.0), (4000.0, 7500.0)],
        "最下階の下端は基部まで下がる"
    );
    let stories = m.node_stories();
    assert_eq!(stories[0], Some(StoryId(0)), "基部の節点が最下階へ収まる");
    assert_eq!(stories[1], Some(StoryId(0)));
    assert_eq!(stories[2], Some(StoryId(1)));

    let m = make_story_model(&[0.0, 4000.0], &[("1F", 0.5), ("2F", 4000.0)]);
    assert_eq!(m.node_stories()[0], Some(StoryId(0)));
}

#[test]
fn test_layers_pair_adjacent_stories() {
    let mut m = make_story_model(
        &[0.0, 4000.0, 7500.0],
        &[("1F", 0.0), ("2F", 4000.0), ("3F", 7500.0)],
    );
    m.stories[1].seismic_weight = Some(1000.0);
    m.stories[2].seismic_weight = Some(800.0);
    m.stories[0].seismic_weight = Some(300.0);

    let layers = m.layers();
    assert_eq!(m.layer_count(), 2);
    assert_eq!(layers.len(), 2);

    assert_eq!(layers[0].index, 0);
    assert_eq!(
        layers[0].name, "1F",
        "層の名前は下端の階名（法令の「1 階」）"
    );
    assert_eq!(layers[0].bottom, StoryId(0));
    assert_eq!(layers[0].top, StoryId(1));
    assert_eq!(layers[0].height, 4000.0);
    assert_eq!(
        layers[0].weight,
        Some(1000.0),
        "層の重量は上端の階が持つ（基部の重量は層に入らない）"
    );

    assert_eq!(layers[1].name, "2F");
    assert_eq!(layers[1].height, 3500.0);
    assert_eq!(layers[1].weight, Some(800.0));
}

#[test]
fn test_mid_height_node_belongs_to_story_but_not_to_diaphragm_level() {
    let m = make_story_model(&[0.0, 2000.0, 4000.0], &[("1F", 0.0), ("2F", 4000.0)]);
    let stories = m.node_stories();
    assert_eq!(stories[0], Some(StoryId(0)), "基部の節点は基部の階");
    assert_eq!(stories[1], Some(StoryId(1)), "中間節点も階には属する");
    assert_eq!(stories[2], Some(StoryId(1)));

    assert!(
        !m.on_diaphragm_level(StoryId(1), 2000.0),
        "中間節点は床面ではない"
    );
    assert!(m.on_diaphragm_level(StoryId(1), 4000.0));
    assert!(m.on_diaphragm_level(StoryId(1), 4000.0 + DIAPHRAGM_LEVEL_TOL_MM));
    assert!(!m.on_diaphragm_level(StoryId(1), 4000.0 + DIAPHRAGM_LEVEL_TOL_MM * 2.0));
}

#[test]
fn test_split_level_floor_shares_story_with_two_diaphragms() {
    let mut m = make_story_model(&[0.0, 4000.0, 4500.0], &[("1F", 0.0), ("2F", 4500.0)]);
    let stories = m.node_stories();
    assert_eq!(stories[1], Some(StoryId(1)), "段差の下側も同じ階");
    assert_eq!(stories[2], Some(StoryId(1)));

    m.constraints
        .push(Constraint::rigid_diaphragm(StoryId(1), NodeId(1), vec![]));
    m.constraints
        .push(Constraint::rigid_diaphragm(StoryId(1), NodeId(2), vec![]));
    assert_eq!(m.diaphragms_of(StoryId(1)).count(), 2);
    assert!(m.node_on_rigid_diaphragm(NodeId(1)));
    assert!(!m.node_on_rigid_diaphragm(NodeId(0)));
}

#[test]
fn test_story_without_diaphragm_is_valid() {
    let m = make_story_model(&[0.0, 4000.0], &[("1F", 0.0), ("2F", 4000.0)]);
    assert_eq!(m.diaphragms_of(StoryId(0)).count(), 0);
    assert!(!m.node_on_rigid_diaphragm(NodeId(1)));
    assert!(m.validate().is_ok());
}

#[test]
fn test_visit_story_ids_covers_all_references() {
    let mut m = make_story_model(&[0.0, 4000.0], &[("1F", 4000.0)]);
    m.nodes[1].story = Some(StoryId(0));
    m.constraints
        .push(Constraint::rigid_diaphragm(StoryId(0), NodeId(1), vec![]));

    let mut seen = 0usize;
    m.visit_story_ids(|sid| {
        seen += 1;
        *sid = StoryId(sid.0 + 10);
    });
    assert_eq!(seen, 3, "階自身・節点の所属階・剛床拘束の 3 箇所");
    assert_eq!(m.stories[0].id, StoryId(10));
    assert_eq!(m.nodes[1].story, Some(StoryId(10)));
    assert_eq!(m.diaphragms_of(StoryId(10)).count(), 1);
}

#[test]
fn test_validate_rejects_stories_out_of_elevation_order() {
    let mut m = make_story_model(&[0.0, 4000.0, 7500.0], &[("1F", 4000.0), ("2F", 7500.0)]);
    assert!(m.validate().is_ok());

    m.stories[1].elevation = Some(1000.0);
    let err = m.validate().expect_err("標高の逆転を検出する");
    let msg = format!("{err}");
    assert!(msg.contains("FL 間高さ"), "{msg}");
}

#[test]
fn test_validate_duplicate_floor_region_boundary() {
    let mut model = Model::default();
    for i in 0..4u32 {
        model.nodes.push(Node {
            id: NodeId(i),
            coord: [i as f64 * 1000.0, 0.0, 0.0],
            restraint: Dof6Mask::FREE,
            mass: None,
            story: None,
            support_spring: None,
        });
    }
    let boundary = vec![NodeId(0), NodeId(1), NodeId(2), NodeId(3)];
    model
        .floor_regions
        .push(FloorRegion::new(FloorRegionId(0), boundary.clone()));
    assert!(model.validate().is_ok());
    model
        .floor_regions
        .push(FloorRegion::new(FloorRegionId(1), boundary));
    assert!(
        model.validate().is_err(),
        "同じ境界の床領域が 2 つある状態は検出されるはず"
    );
}

#[test]
fn test_validate_duplicate_floor_assignment_region_boundary() {
    use crate::model::Slab;
    let mut model = Model::default();
    for (i, (x, y)) in [(0.0, 0.0), (1000.0, 0.0), (1000.0, 1000.0), (0.0, 1000.0)]
        .into_iter()
        .enumerate()
    {
        model.nodes.push(Node {
            id: NodeId(i as u32),
            coord: [x, y, 0.0],
            restraint: Dof6Mask::FREE,
            mass: None,
            story: None,
            support_spring: None,
        });
    }
    let boundary = vec![NodeId(0), NodeId(1), NodeId(2), NodeId(3)];
    model.add_enclosed_slab_from_nodes(&boundary, SlabPlate::default());
    assert!(model.validate().is_ok());
    let duplicate = model.floor_assignment_regions.regions[0].boundary.clone();
    model
        .floor_assignment_regions
        .regions
        .push(crate::model::FloorPlateAssignmentRegion {
            id: crate::model::FloorPlateAssignmentRegionId(99),
            boundary: duplicate,
            assignment: crate::model::PlateAssignment::Plate(SlabId(1)),
        });
    model.slabs.push(Slab {
        id: SlabId(1),
        plate: SlabPlate::default(),
        reference_story: None,
        vertical_eccentricity_mm: None,
    });
    assert!(
        model.validate().is_err(),
        "同じ境界の割当領域が 2 つある状態は検出されるはず"
    );
}

#[test]
fn test_add_enclosed_slab_reuses_no_plate_region() {
    use crate::model::{PlateAssignment, SlabPlate};
    let mut model = Model::default();
    for (i, (x, y)) in [(0.0, 0.0), (1000.0, 0.0), (1000.0, 1000.0), (0.0, 1000.0)]
        .into_iter()
        .enumerate()
    {
        model.nodes.push(Node {
            id: NodeId(i as u32),
            coord: [x, y, 0.0],
            restraint: Dof6Mask::FREE,
            mass: None,
            story: None,
            support_spring: None,
        });
    }
    let boundary = vec![NodeId(0), NodeId(1), NodeId(2), NodeId(3)];
    let first = model.add_enclosed_slab_from_nodes(&boundary, SlabPlate::default());
    assert_eq!(model.floor_assignment_regions.regions.len(), 1);
    model.retain_slabs(|slab| slab.id != first);
    assert!(model.slabs.is_empty());
    let region = model.floor_assignment_regions.regions[0].id;
    model
        .floor_assignment_regions
        .get_mut(region)
        .expect("割当領域")
        .assignment = PlateAssignment::NoPlate;

    let slab = model.add_enclosed_slab_from_nodes(&boundary, SlabPlate::default());
    assert_eq!(model.slabs.len(), 1);
    assert!(
        model.floor_assignment_regions.regions.len() == 1,
        "領域を増やさない"
    );
    assert_eq!(
        model
            .floor_assignment_regions
            .get(region)
            .unwrap()
            .assignment,
        PlateAssignment::Plate(slab)
    );
    assert!(model.validate().is_ok(), "{:?}", model.validate());
}

#[test]
fn test_validate_enclosed_wall_plate_requires_assignment_region() {
    use crate::model::WallPlate;
    let model = Model {
        nodes: vec![Node {
            id: NodeId(0),
            coord: [0.0; 3],
            restraint: Dof6Mask::FREE,
            mass: None,
            story: None,
            support_spring: None,
        }],
        wall_plates: vec![WallPlate {
            opening_height_uses_beam_tops: false,
            dl_support: None,
            self_weight_shares: Vec::new(),
            id: WallPlateId(0),
            section: None,
            opening_weight: 0.0,
            openings: vec![],
            loads: vec![],
            slit: Default::default(),
        }],
        ..Default::default()
    };
    assert!(
        model.validate().is_err(),
        "割当領域に割り当てられていない囲まれた壁版は検出されるはず"
    );
}

#[test]
fn test_validate_duplicate_enclosed_wall_plate_boundary() {
    use crate::model::WallPlate;
    let mut model = Model::default();
    for i in 0..4u32 {
        model.nodes.push(Node {
            id: NodeId(i),
            coord: [i as f64 * 1000.0, 0.0, 0.0],
            restraint: Dof6Mask::FREE,
            mass: None,
            story: None,
            support_spring: None,
        });
    }
    let boundary = vec![NodeId(0), NodeId(1), NodeId(2), NodeId(3)];
    let empty = WallPlate {
        opening_height_uses_beam_tops: false,
        dl_support: None,
        self_weight_shares: Vec::new(),
        id: WallPlateId(0),
        section: None,
        opening_weight: 0.0,
        openings: vec![],
        loads: vec![],
        slit: Default::default(),
    };
    model.add_enclosed_wall_plate_from_nodes(&boundary, empty.clone());
    assert!(model.validate().is_ok(), "{:?}", model.validate().err());
    model.add_enclosed_wall_plate_from_nodes(&boundary, empty);
    assert!(
        model.validate().is_err(),
        "同じ境界の壁版が 2 つある状態は検出されるはず"
    );
}

#[test]
fn test_validate_duplicate_wall_region_boundary() {
    use crate::model::WallRegion;
    let mut model = Model::default();
    for i in 0..4u32 {
        model.nodes.push(Node {
            id: NodeId(i),
            coord: [i as f64 * 1000.0, 0.0, 0.0],
            restraint: Dof6Mask::FREE,
            mass: None,
            story: None,
            support_spring: None,
        });
    }
    let boundary = vec![NodeId(0), NodeId(1), NodeId(2), NodeId(3)];
    model.wall_regions = vec![WallRegion::new(WallRegionId(0), boundary.clone())];
    assert!(model.validate().is_ok());
    model
        .wall_regions
        .push(WallRegion::new(WallRegionId(1), boundary));
    assert!(
        model.validate().is_err(),
        "同じ境界の壁領域が 2 つある状態は検出されるはず"
    );
}

#[test]
fn test_validate_wall_plate_shared_by_two_wall_regions() {
    use crate::model::{WallPlate, WallRegion};
    let mut model = Model::default();
    for i in 0..4u32 {
        model.nodes.push(Node {
            id: NodeId(i),
            coord: [i as f64 * 1000.0, 0.0, 0.0],
            restraint: Dof6Mask::FREE,
            mass: None,
            story: None,
            support_spring: None,
        });
    }
    model.add_enclosed_wall_plate_from_nodes(
        &[NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
        WallPlate {
            opening_height_uses_beam_tops: false,
            dl_support: None,
            self_weight_shares: Vec::new(),
            id: WallPlateId(0),
            section: None,
            opening_weight: 0.0,
            openings: vec![],
            loads: vec![],
            slit: Default::default(),
        },
    );
    model.wall_regions = vec![
        WallRegion {
            wall_plate_ids: vec![WallPlateId(0)],
            ..WallRegion::new(WallRegionId(0), vec![])
        },
        WallRegion {
            wall_plate_ids: vec![WallPlateId(0)],
            ..WallRegion::new(WallRegionId(1), vec![])
        },
    ];
    assert!(
        model.validate().is_err(),
        "壁版が複数の壁領域から参照されている状態は検出されるはず"
    );
}

#[test]
fn infer_free_end_for_cantilever_beam() {
    let mut model = two_node_model(&[
        [0.0, 0.0, 0.0],
        [6000.0, 0.0, 0.0],
        [3000.0, 0.0, 0.0],
        [3000.0, 3000.0, 0.0],
    ]);
    push_element_beam(&mut model, 0, 0, 1);
    model.unassigned_beams.push(SecondaryMember {
        display_local_axis: None,
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        gravity_end_shares: None,
        post_distances: None,
        lateral_bracing_exclusions: None,
        id: SecondaryMemberId(0),
        kind: SecondaryMemberKind::Beam,
        ends: SecondaryMemberEnds::Detached([[3000.0, 0.0, 0.0], [3000.0, 3000.0, 0.0]]),
        section: None,
        name: "CA".into(),
    });

    let report = model.anchorize_secondary_members();
    assert_eq!(report.inferred_free_ends.len(), 1);
    assert!(model.unassigned_beams[0].is_cantilever());
}

#[test]
fn infer_free_end_for_tip_rib_on_cantilevers() {
    let mut model = two_node_model(&[
        [0.0, 0.0, 0.0],
        [6000.0, 0.0, 0.0],
        [1000.0, 0.0, 0.0],
        [1000.0, 3000.0, 0.0],
        [5000.0, 0.0, 0.0],
        [5000.0, 3000.0, 0.0],
    ]);
    push_element_beam(&mut model, 0, 0, 1);
    for (nodes, name) in [([2u32, 3u32], "CA"), ([4, 5], "CB"), ([3, 5], "RIB")] {
        push_secondary_beam(&mut model, nodes, name);
    }

    let report = model.anchorize_secondary_members();
    let by_name = |name: &str| {
        model
            .unassigned_beams
            .iter()
            .find(|sm| sm.name == name)
            .expect("小梁")
    };
    assert_eq!(
        report.inferred_free_ends.len(),
        2,
        "片持ち 2 本の先端だけが Free"
    );
    assert!(by_name("CA").is_cantilever());
    assert!(by_name("CB").is_cantilever());
    assert!(!by_name("RIB").is_cantilever());
}

fn two_node_model(coords: &[[f64; 3]]) -> Model {
    let mut model = Model::default();
    for (i, c) in coords.iter().enumerate() {
        model.nodes.push(Node {
            id: NodeId(i as u32),
            coord: *c,
            restraint: Dof6Mask::FREE,
            mass: None,
            story: None,
            support_spring: None,
        });
    }
    model
}

fn push_element_beam(model: &mut Model, id: u32, i: u32, j: u32) {
    model.elements.push(ElementData {
        id: ElemId(id),
        kind: ElementKind::Beam,
        nodes: smallvec::smallvec![NodeId(i), NodeId(j)],
        section: None,
        local_axis: LocalAxis {
            ref_vector: [0.0, 0.0, 1.0],
        },
        end_cond: [EndCondition::Fixed, EndCondition::Fixed],
        force_regime: ForceRegime::default(),
        rigid_zone: Default::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    });
}

fn push_secondary_beam(model: &mut Model, nodes: [u32; 2], name: &str) {
    let coord = |i: u32| model.node(NodeId(i)).map(|n| n.coord).unwrap_or([0.0; 3]);
    let (a, b) = (coord(nodes[0]), coord(nodes[1]));
    let id = model.alloc_secondary_member_id();
    model.unassigned_beams.push(SecondaryMember {
        display_local_axis: None,
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        gravity_end_shares: None,
        post_distances: None,
        lateral_bracing_exclusions: None,
        id,
        kind: SecondaryMemberKind::Beam,
        ends: SecondaryMemberEnds::Detached([a, b]),
        section: None,
        name: name.into(),
    });
}

#[test]
fn infer_does_not_free_collinear_spliced_beams() {
    let mut model = two_node_model(&[
        [-1000.0, 0.0, 0.0],
        [0.0, 0.0, 0.0],
        [6000.0, 0.0, 0.0],
        [7000.0, 0.0, 0.0],
        [3000.0, 0.0, 0.0],
    ]);
    push_element_beam(&mut model, 0, 0, 1);
    push_element_beam(&mut model, 1, 2, 3);
    push_secondary_beam(&mut model, [1, 4], "A");
    push_secondary_beam(&mut model, [4, 2], "B");

    let report = model.anchorize_secondary_members();
    assert!(
        report.inferred_free_ends.is_empty(),
        "継ぎ目は自由端にしない: {:?}",
        report.inferred_free_ends
    );
    for sm in &model.unassigned_beams {
        assert!(sm.is_detached(), "継ぎ目側はアンカーへ解決できない");
    }
}

#[test]
fn infer_treats_small_offset_splice_as_continuous() {
    let mut model = two_node_model(&[
        [-1000.0, 0.0, 0.0],
        [0.0, 0.0, 0.0],
        [6000.0, 3.0, 0.0],
        [7000.0, 3.0, 0.0],
        [3000.0, 0.0, 0.0],
    ]);
    push_element_beam(&mut model, 0, 0, 1);
    push_element_beam(&mut model, 1, 2, 3);
    push_secondary_beam(&mut model, [1, 4], "A");
    push_secondary_beam(&mut model, [4, 2], "B");

    let report = model.anchorize_secondary_members();
    assert!(
        report.inferred_free_ends.is_empty(),
        "許容内の折れは自由端にしない: {:?}",
        report.inferred_free_ends
    );
}

#[test]
fn infer_frees_cantilever_tip_with_oblique_rib() {
    let mut model = two_node_model(&[
        [0.0, 0.0, 0.0],
        [6000.0, 0.0, 0.0],
        [3000.0, 0.0, 0.0],
        [3000.0, 3000.0, 0.0],
        [3776.5, 5897.8, 0.0],
    ]);
    push_element_beam(&mut model, 0, 0, 1);
    push_secondary_beam(&mut model, [2, 3], "CA");
    push_secondary_beam(&mut model, [3, 4], "RIB");

    let report = model.anchorize_secondary_members();
    let by_name = |name: &str| {
        model
            .unassigned_beams
            .iter()
            .find(|sm| sm.name == name)
            .expect("小梁")
    };
    assert_eq!(
        report.inferred_free_ends.len(),
        2,
        "両者の先端が Free: {:?}",
        report.inferred_free_ends
    );
    assert!(by_name("CA").is_cantilever());
    assert!(by_name("RIB").is_detached());
}

#[test]
fn infer_does_not_free_floating_beam() {
    let mut model = two_node_model(&[[0.0, 0.0, 0.0], [3000.0, 0.0, 0.0]]);
    push_secondary_beam(&mut model, [0, 1], "FL");

    let report = model.anchorize_secondary_members();
    assert!(
        report.inferred_free_ends.is_empty(),
        "{:?}",
        report.inferred_free_ends
    );
    assert!(model.unassigned_beams[0].is_detached());
}

#[test]
fn infer_free_end_for_cantilever_post() {
    let mut model = two_node_model(&[[0.0, 0.0, 0.0], [6000.0, 0.0, 0.0], [0.0, 0.0, 3000.0]]);
    push_element_beam(&mut model, 0, 0, 1);
    model.unassigned_posts.push(SecondaryMember {
        display_local_axis: None,
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        gravity_end_shares: None,
        post_distances: None,
        lateral_bracing_exclusions: None,
        id: SecondaryMemberId(0),
        kind: SecondaryMemberKind::Post,
        ends: SecondaryMemberEnds::Detached([[0.0, 0.0, 0.0], [0.0, 0.0, 3000.0]]),
        section: None,
        name: "P".into(),
    });

    let report = model.anchorize_secondary_members();
    assert_eq!(report.inferred_free_ends.len(), 1);
    assert!(model.unassigned_posts[0].is_cantilever());
}
#[test]
fn ダンパー総重量の公開入力は旧装置重量を読み替えない() {
    let spec: DamperSpec = serde_json::from_str(r#"{"elem":0,"total_weight":19613.3}"#).unwrap();
    assert_eq!(spec.total_weight, 19613.3);
    assert!(serde_json::from_str::<DamperSpec>(
        r#"{"elem":0,"device_weight":20000,"device_length":1000,"support_area":5000}"#
    )
    .is_err());
    assert!(serde_json::from_str::<DamperSpec>(
        r#"{"elem":0,"total_weight":19613.3,"device_weight":20000}"#
    )
    .is_err());
}

#[test]
fn rc_beam_reference_is_explicit_persistent_and_survives_member_operations() {
    let mut model = Model::default();
    let elem = ElemId(4);
    assert_eq!(model.member_rc_beam_reference(elem), None);
    model.set_member_rc_beam_reference(
        elem,
        Some(RcBeamReference::AntisymmetricHalfMemberWithoutAxialForce),
    );
    model.set_member_hysteresis(elem, HysteresisModel::Takeda);
    model.set_member_hysteresis_th(elem, Some(HysteresisModel::Retrograde));
    model.set_member_hysteresis(elem, HysteresisModel::Auto);
    model.set_member_hysteresis_th(elem, None);
    assert_eq!(
        model.member_rc_beam_reference(elem),
        Some(RcBeamReference::AntisymmetricHalfMemberWithoutAxialForce)
    );
    let encoded = rmp_serde::to_vec_named(&model).unwrap();
    let mut decoded: Model = rmp_serde::from_slice(&encoded).unwrap();
    assert_eq!(
        decoded.member_rc_beam_reference(elem),
        Some(RcBeamReference::AntisymmetricHalfMemberWithoutAxialForce)
    );
    decoded.shift_elem_attr_refs(|id| {
        if *id == elem {
            *id = ElemId(7);
        }
    });
    assert_eq!(decoded.member_rc_beam_reference(elem), None);
    assert_eq!(
        decoded.member_rc_beam_reference(ElemId(7)),
        Some(RcBeamReference::AntisymmetricHalfMemberWithoutAxialForce)
    );
    let attrs = decoded.take_elem_attrs(ElemId(7));
    assert_eq!(decoded.member_rc_beam_reference(ElemId(7)), None);
    decoded.restore_elem_attrs(ElemId(8), attrs);
    assert_eq!(
        decoded.member_rc_beam_reference(ElemId(8)),
        Some(RcBeamReference::AntisymmetricHalfMemberWithoutAxialForce)
    );
    decoded.set_member_rc_beam_reference(ElemId(8), None);
    assert!(decoded.member_hysteresis_attrs.is_empty());
    let missing: MemberHysteresisAttr =
        serde_json::from_str(r#"{"elem":4,"rule":"Auto","rule_th":null}"#).unwrap();
    assert_eq!(missing.rc_beam_reference, None);
}

#[test]
fn seismic_generation_snapshot_id_visits_keep_keys_stale_and_drop_deleted_node_origins() {
    use crate::dof::Dof6Mask;
    let mut model = Model {
        seismic_weight_generation: Some(SeismicWeightGeneration {
            input_key: vec![1, 2],
            output_key: vec![3, 4],
            released_nodes: vec![ReleasedNodeWeight {
                node: NodeId(3),
                weight_n: 50.,
                lumped_mass_t: 0.004,
            }],
            calculated_weights: vec![(StoryId(2), 123.0)],
            automatic_node_stories: Vec::new(),
            automatic_diaphragms: vec![Constraint::rigid_diaphragm(
                StoryId(2),
                NodeId(4),
                vec![NodeId(1), NodeId(3)],
            )],
            automatic_master_restraints: vec![(NodeId(4), Dof6Mask::FIXED)],
        }),
        ..Default::default()
    };
    model.visit_story_ids(|id| id.0 += 1);
    model.visit_node_ids(|id| id.0 += 2);
    let record = model.seismic_weight_generation.as_ref().unwrap();
    assert_eq!(record.calculated_weights, vec![(StoryId(3), 123.0)]);
    assert_eq!(record.released_nodes[0].node, NodeId(5));
    assert_eq!(
        record.automatic_diaphragms,
        vec![Constraint::rigid_diaphragm(
            StoryId(3),
            NodeId(6),
            vec![NodeId(3), NodeId(5)]
        )]
    );
    assert_eq!(
        record.automatic_master_restraints,
        vec![(NodeId(6), Dof6Mask::FIXED)]
    );
    assert_eq!(record.input_key, vec![1, 2]);
    assert_eq!(record.output_key, vec![3, 4]);
    model
        .seismic_weight_generation
        .as_mut()
        .unwrap()
        .retain_node_references(|node| node != NodeId(5));
    assert!(model
        .seismic_weight_generation
        .as_ref()
        .unwrap()
        .released_nodes
        .is_empty());
    assert!(model
        .seismic_weight_generation
        .as_ref()
        .unwrap()
        .automatic_diaphragms
        .is_empty());
    model
        .seismic_weight_generation
        .as_mut()
        .unwrap()
        .retain_node_references(|node| node != NodeId(6));
    assert!(model
        .seismic_weight_generation
        .as_ref()
        .unwrap()
        .automatic_master_restraints
        .is_empty());
}

#[test]
fn frame_node_count_matrix_and_support_axes() {
    for kind in [ElementKind::Beam, ElementKind::Brace] {
        let mut model = two_node_model(&[
            [0.0, 0.0, 0.0],
            [3000.0, 0.0, 0.0],
            [6000.0, 0.0, 0.0],
            [9000.0, 0.0, 0.0],
        ]);
        push_element_beam(&mut model, 0, 0, 1);
        model.elements[0].kind = kind;
        for count in 0..=4 {
            model.elements[0].nodes = (0..count).map(NodeId).collect();
            if count == 2 {
                model.validate().unwrap();
                assert_eq!(
                    model.support_member_axis(SupportMemberId::Primary(ElemId(0))),
                    Some(([0.0; 3], [3000.0, 0.0, 0.0]))
                );
            } else {
                let reason = model.validate_frame_node_counts().unwrap_err().to_string();
                assert_eq!(model.validate().unwrap_err().to_string(), reason);
                assert!(
                    reason.contains("ElemId(0)")
                        && reason.contains(&format!("kind={kind:?}"))
                        && reason.contains(&format!("実節点数={count}"))
                        && reason.contains("期待節点数=2")
                        && reason.contains("入力NodeId列=")
                );
                assert!(model
                    .support_member_axis(SupportMemberId::Primary(ElemId(0)))
                    .is_none());
            }
        }
        model.elements[0].nodes = [NodeId(0), NodeId(0)].into_iter().collect();
        assert!(model
            .validate_frame_node_counts()
            .unwrap_err()
            .to_string()
            .contains("異なる2節点"));
        model.elements[0].nodes = [NodeId(0), NodeId(1)].into_iter().collect();
        model.nodes[1].coord = model.nodes[0].coord;
        model.validate_frame_node_counts().unwrap();
    }
    for kind in [
        ElementKind::Wall,
        ElementKind::PanelZone,
        ElementKind::NodalSpring,
        ElementKind::Damper,
    ] {
        let element = ElementData {
            id: ElemId(0),
            kind,
            nodes: (0..4).map(NodeId).collect(),
            section: None,
            local_axis: LocalAxis {
                ref_vector: [0.0, 0.0, 1.0],
            },
            end_cond: [EndCondition::Fixed; 2],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        };
        element.validate_frame_node_count().unwrap();
    }
}

#[test]
fn frame_node_guard_keeps_four_node_area_elements_and_distinct_zero_length_springs() {
    let mut model = Model {
        nodes: (0..4)
            .map(|i| Node {
                id: NodeId(i),
                coord: [
                    if i % 2 == 0 { 0.0 } else { 1000.0 },
                    if i < 2 { 0.0 } else { 1000.0 },
                    0.0,
                ],
                restraint: Dof6Mask::FREE,
                mass: None,
                story: None,
                support_spring: None,
            })
            .collect(),
        ..Default::default()
    };
    let mut element = ElementData {
        id: ElemId(0),
        kind: ElementKind::Wall,
        nodes: (0..4).map(NodeId).collect(),
        section: None,
        local_axis: LocalAxis {
            ref_vector: [0.0, 0.0, 1.0],
        },
        end_cond: [EndCondition::Fixed; 2],
        force_regime: ForceRegime::default(),
        rigid_zone: Default::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    };
    model.elements = vec![element.clone()];
    model.validate().unwrap();
    model.nodes[1].coord = model.nodes[0].coord;
    element.nodes = vec![NodeId(0), NodeId(1)].into();
    element.kind = ElementKind::NodalSpring;
    model.elements = vec![element];
    model.validate().unwrap();
}

#[test]
fn local_frame_guard_distinguishes_zero_length_members_from_nodal_spring() {
    let mut model = Model {
        nodes: (0..2)
            .map(|id| Node {
                id: NodeId(id),
                coord: [0.0; 3],
                restraint: Dof6Mask::FREE,
                mass: None,
                story: None,
                support_spring: None,
            })
            .collect(),
        ..Default::default()
    };
    model
        .sections
        .push(Section::zero(SectionId(0), "局所軸検査".into()));
    model.elements.push(ElementData {
        id: ElemId(12),
        kind: ElementKind::Beam,
        nodes: [NodeId(0), NodeId(1)].into_iter().collect(),
        section: Some(SectionId(0)),
        local_axis: LocalAxis {
            ref_vector: [1.0, 0.0, 0.0],
        },
        end_cond: [EndCondition::Fixed; 2],
        force_regime: ForceRegime::default(),
        rigid_zone: Default::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    });
    let error = model.validate_local_frames().unwrap_err();
    assert!(
        error.contains("部材 ID 12") && error.contains("零長"),
        "{error}"
    );
    model.elements[0].kind = ElementKind::NodalSpring;
    model.validate_local_frames().unwrap();
    model.elements[0].local_axis.ref_vector[0] = f64::NAN;
    for length_mm in [0.0, 0.5e-9, 1e-9, 2e-9] {
        model.nodes[1].coord = [length_mm, 0.0, 0.0];
        if length_mm < 1e-9 {
            model.validate_local_frames().unwrap();
        } else {
            let error = model.validate_local_frames().unwrap_err();
            assert!(
                error.contains("部材 ID 12") && error.contains("非有限"),
                "{error}"
            );
        }
    }
}

mod rc_section_reference_resolution {
    use super::*;
    use crate::section_shape::*;

    fn purpose_shapes() -> Vec<(
        SectionShape,
        FrameSectionUse,
        SecondaryMemberKind,
        &'static str,
    )> {
        vec![
            (
                SectionShape::RcBeamRect {
                    b: 300.0,
                    d: 500.0,
                    rebar: RcBeamRebar {
                        main_dia: crate::section_shape::RebarSize::DiameterMm(22.0),
                        top: vec![3],
                        bottom: vec![4],
                        cover: 40.0,
                        stirrup: BeamStirrup {
                            dia: crate::section_shape::RebarSize::DiameterMm(10.0),
                            pitch: 150.0,
                            legs: 2,
                        },
                    },
                },
                FrameSectionUse::Girder,
                SecondaryMemberKind::Post,
                "RC 梁用断面は大梁・小梁専用",
            ),
            (
                SectionShape::RcColumnRect {
                    b: 600.0,
                    d: 600.0,
                    rebar: RcRectColumnRebar {
                        main_dia: crate::section_shape::RebarSize::DiameterMm(19.0),
                        x: vec![4],
                        y: vec![4],
                        cover: 40.0,
                        hoop: RectColumnHoop {
                            dia: crate::section_shape::RebarSize::DiameterMm(10.0),
                            pitch: 150.0,
                            legs_x: 2,
                            legs_y: 2,
                        },
                    },
                },
                FrameSectionUse::Column,
                SecondaryMemberKind::Beam,
                "RC 柱用断面は柱・間柱専用",
            ),
            (
                SectionShape::RcColumnCircle {
                    d: 600.0,
                    rebar: RcCircleColumnRebar {
                        main_dia: crate::section_shape::RebarSize::DiameterMm(19.0),
                        count: 12,
                        cover: 40.0,
                        hoop: CircleColumnHoop {
                            kind: crate::section_shape::CircleColumnHoopKind::Other,
                            dia: crate::section_shape::RebarSize::DiameterMm(10.0),
                            pitch: 150.0,
                        },
                    },
                },
                FrameSectionUse::Column,
                SecondaryMemberKind::Beam,
                "RC 柱用断面は柱・間柱専用",
            ),
        ]
    }

    fn secondary_model(section: Section, kind: SecondaryMemberKind, assigned: bool) -> Model {
        let mut sm = test_secondary(kind, 674, "用途参照検証");
        sm.section = Some(section.id);
        let mut model = Model {
            sections: vec![section],
            ..Default::default()
        };
        match (kind, assigned) {
            (SecondaryMemberKind::Beam, false) => model.unassigned_beams.push(sm),
            (SecondaryMemberKind::Post, false) => model.unassigned_posts.push(sm),
            (SecondaryMemberKind::Beam, true) => {
                let mut region = FloorRegion::new(FloorRegionId(0), vec![]);
                region.secondary_beams.push(sm);
                model.floor_regions.push(region);
            }
            (SecondaryMemberKind::Post, true) => {
                let mut region = WallRegion::new(WallRegionId(0), vec![]);
                region.posts.push(sm);
                model.wall_regions.push(region);
            }
        }
        model
    }

    #[test]
    fn noncanonical_ids_do_not_hide_inverse_secondary_rc_purposes() {
        for (shape, _, wrong_kind, reason) in purpose_shapes() {
            shape.validate_rebar().unwrap();
            for id in [SectionId(7), SectionId(1)] {
                for assigned in [false, true] {
                    let normal_kind = match wrong_kind {
                        SecondaryMemberKind::Beam => SecondaryMemberKind::Post,
                        SecondaryMemberKind::Post => SecondaryMemberKind::Beam,
                    };
                    let mut section = shape.to_section(id, "RC".into());
                    section.frame_use = Some(normal_kind.section_use());
                    let unrelated = || Section {
                        frame_use: Some(FrameSectionUse::Girder),
                        ..Section::zero(SectionId(9), "別ID".into())
                    };
                    let mut model = secondary_model(section.clone(), wrong_kind, assigned);
                    if id == SectionId(1) {
                        model.sections.push(unrelated());
                    }
                    assert_eq!(model.section(id), Some(&section));
                    let error = model.validate_section_uses().unwrap_err().to_string();
                    assert!(
                        error.contains("SecondaryMemberId(674)")
                            && error.contains(&format!("SectionId({})", id.0))
                            && error.contains(reason),
                        "{error}"
                    );
                    let mut normal = secondary_model(section, normal_kind, assigned);
                    if id == SectionId(1) {
                        normal.sections.push(unrelated());
                    }
                    assert!(normal.validate_section_uses().is_ok());
                }
            }
        }
    }

    #[test]
    fn noncanonical_primary_rc_sections_reject_missing_use_or_brace_assignment() {
        for (shape, correct_use, _, reason) in purpose_shapes() {
            for kind in [ElementKind::Beam, ElementKind::Brace] {
                let mut section = shape.to_section(SectionId(7), "RC".into());
                if matches!(kind, ElementKind::Brace) {
                    section.frame_use = Some(correct_use);
                }
                let model = Model {
                    sections: vec![section],
                    elements: vec![ElementData {
                        id: ElemId(674),
                        kind,
                        section: Some(SectionId(7)),
                        nodes: [NodeId(0), NodeId(1)].into_iter().collect(),
                        local_axis: LocalAxis {
                            ref_vector: [0.0, 0.0, 1.0],
                        },
                        end_cond: [EndCondition::Fixed; 2],
                        force_regime: ForceRegime::default(),
                        rigid_zone: Default::default(),
                        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
                        plastic_zone: None,
                        spring: None,
                    }],
                    ..Default::default()
                };
                let error = model.validate_section_uses().unwrap_err().to_string();
                assert!(error.contains("SectionId(7)"), "{error}");
                if kind == ElementKind::Beam {
                    assert!(error.contains("用途が未指定"), "{error}");
                } else {
                    assert!(
                        error.contains("ElemId(674)") && error.contains(reason),
                        "{error}"
                    );
                }
            }
        }
    }

    #[test]
    fn duplicate_section_ids_use_canonical_then_first_fallback_like_section_lookup() {
        let (shape, _, _, _) = purpose_shapes().remove(0);
        for (id, rc_first, reject) in [
            (1, true, false),
            (1, false, true),
            (7, true, true),
            (7, false, false),
        ] {
            let mut rc = shape.to_section(SectionId(id), "RC梁".into());
            rc.frame_use = Some(FrameSectionUse::Beam);
            let general = Section {
                frame_use: Some(FrameSectionUse::Post),
                ..Section::zero(SectionId(id), "直接入力".into())
            };
            let mut model = secondary_model(rc.clone(), SecondaryMemberKind::Post, false);
            model.sections = if rc_first {
                vec![rc, general]
            } else {
                vec![general, rc]
            };
            assert_eq!(
                model.section(SectionId(id)).unwrap().shape.is_some(),
                reject
            );
            let result = model.validate_section_uses();
            if reject {
                let error = result.unwrap_err().to_string();
                assert!(
                    error.contains("RC 梁用断面") && error.contains("SecondaryMemberId(674)"),
                    "{error}"
                );
            } else {
                assert!(result.is_ok(), "{result:?}");
            }
        }
        let mut general = secondary_model(
            Section {
                frame_use: Some(FrameSectionUse::Post),
                ..Section::zero(SectionId(7), "直接入力".into())
            },
            SecondaryMemberKind::Post,
            false,
        );
        general.unassigned_posts[0].section = Some(SectionId(99));
        assert!(general.section(SectionId(99)).is_none());
        assert!(general
            .validate_section_uses()
            .unwrap_err()
            .to_string()
            .contains("SectionId(99)"));
    }
}

#[test]
fn model_equality_distinguishes_each_multi_opening_mode() {
    for mode in [
        MultiOpeningMode::Equivalent,
        MultiOpeningMode::Envelope,
        MultiOpeningMode::Auto,
    ] {
        let model = Model {
            multi_opening_mode: mode,
            ..Default::default()
        };
        for other in [
            MultiOpeningMode::Equivalent,
            MultiOpeningMode::Envelope,
            MultiOpeningMode::Auto,
        ] {
            let changed = Model {
                multi_opening_mode: other,
                ..Default::default()
            };
            assert_eq!(model.eq_ignoring_dofmap(&changed), mode == other);
        }
    }
}

#[test]
fn model_equality_ignores_only_temporary_analysis_fields() {
    let model = two_node_model(&[[0.; 3], [1000., 0., 0.]]);
    let mut derived = model.clone();
    derived.dof_map = crate::dof::DofMap::build(&model);
    derived
        .generated_wall_origins
        .insert(ElemId(42), WallPlateId(7));
    assert!(model.eq_ignoring_dofmap(&derived));
    assert!(derived.eq_ignoring_dofmap(&model));
}
