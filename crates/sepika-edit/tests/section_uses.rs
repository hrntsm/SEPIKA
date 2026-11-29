use sepika_core::{ids::*, model::*};
use sepika_edit::{
    AddCatalogSection, AddMember, AddNode, AddSectionShape, AssignSlabToFloorPlateRegion,
    AssignWallPlateToRegion, DetectPlacementRegions, EditCommand, PlaceSecondaryMember,
    RestoreSection, SecondaryParent, SetElementSection, SetFloorRegionBeamSection,
    SetSecondaryMemberSection, SetWallRegionPostSection, UndoStack,
};

#[test]
fn public_registration_rejects_missing_use_without_using_it_as_an_identity_key() {
    use sepika_core::section_shape::SectionShape;
    let mut model = Model::default();
    let mut history = UndoStack::default();
    let shape = SectionShape::SteelFlatBar {
        width: 50.0,
        thick: 20.0,
    };
    let missing: [Box<dyn EditCommand>; 4] = [
        Box::new(AddSectionShape {
            shape,
            name: "X".into(),
            new_id: SectionId(0),
            floor: Some("2".into()),
            frame_use: None,
        }),
        Box::new(AddCatalogSection {
            section: Section::zero(SectionId(0), "X".into()),
        }),
        Box::new(AddCatalogSection {
            section: SectionShape::RcSlab { thickness: 150.0 }.to_section(SectionId(0), "S".into()),
        }),
        Box::new(AddCatalogSection {
            section: SectionShape::RcWall {
                thickness: 150.0,
                ps: 0.0025,
                pwh_ratio: None,
                pwv_ratio: None,
            }
            .to_section(SectionId(0), "W".into()),
        }),
    ];
    for command in missing {
        assert!(!history.run(&mut model, command));
        assert!(history.last_error().unwrap().contains("用途が未指定"));
        assert!(model.sections.is_empty());
        assert!(!history.can_undo());
    }

    let register = |floor: &str, usage| {
        let mut section = Section::zero(SectionId(0), "X".into());
        section.frame_use = Some(usage);
        section.floor = Some(floor.into());
        Box::new(AddCatalogSection { section })
    };
    assert!(history.run(&mut model, register("2", FrameSectionUse::Girder)));
    assert!(!history.run(&mut model, register("2", FrameSectionUse::Beam)));
    assert!(history.run(&mut model, register("3", FrameSectionUse::Beam)));
    assert_eq!(model.sections.len(), 2);
}

fn frame_edge(id: u32, a: u32, b: u32) -> ElementData {
    ElementData {
        id: ElemId(id),
        kind: ElementKind::Beam,
        nodes: vec![NodeId(a), NodeId(b)].into(),
        section: None,
        local_axis: LocalAxis {
            ref_vector: [1., 1., 1.],
        },
        end_cond: [EndCondition::Fixed; 2],
        force_regime: ForceRegime::default(),
        rigid_zone: Default::default(),
        end_offsets_mm: [[0.; 3]; 2],
        plastic_zone: None,
        spring: None,
    }
}

#[test]
fn existing_attached_slab_without_support_allows_unrelated_edits_and_repair() {
    let mut model = Model::default();
    let mut history = UndoStack::default();
    for x in [0., 4000.] {
        assert!(history.run(
            &mut model,
            Box::new(AddNode {
                coord: [x, 0., 0.],
                restraint: Default::default(),
            }),
        ));
    }
    let slab = Slab {
        shape: SlabShape::Attached {
            anchor: RegionAnchor::Line {
                nodes: [NodeId(0), NodeId(1)],
                span: [0., 1.],
                transfer: LoadTransfer::Anchor,
            },
            extent: [2000.; 2],
        },
        plate: SlabPlate {
            loads: vec![AreaLoad {
                kind: "手入力".into(),
                value: 0.001,
            }],
            ..Default::default()
        },
        id: SlabId(0),
        reference_story: None,
        vertical_eccentricity_mm: None,
        tip_loads: Vec::new(),
    };
    model.slabs.push(slab.clone());
    assert!(model.validate_attached_slab_placement(&slab).is_err());
    let mut history = UndoStack::default();
    assert!(history.run(
        &mut model,
        Box::new(AddNode {
            coord: [8000., 0., 0.],
            restraint: Default::default(),
        }),
    ));
    assert!(history.run(
        &mut model,
        Box::new(AddMember {
            elem: frame_edge(0, 0, 1)
        })
    ));
    assert!(model.validate_attached_slab_placement(&slab).is_ok());
    assert_eq!(model.slabs, [slab]);
}

#[test]
fn first_assignment_sets_use_until_explicit_release() {
    let mut model = Model::default();
    for (id, usage) in FrameSectionUse::ALL.into_iter().enumerate() {
        let mut sec = Section::zero(SectionId(id as u32), usage.label().into());
        sec.frame_use = Some(usage);
        model.sections.push(sec);
    }
    model.elements.push(frame_edge(0, 0, 1));
    let assign = |section| {
        Box::new(SetElementSection {
            elem: ElemId(0),
            section,
        })
    };
    let mut history = UndoStack::default();
    assert!(history.run(&mut model, assign(Some(SectionId(0)))));
    let revision = history.revision();
    for rejected in [SectionId(1), SectionId(3), SectionId(42)] {
        assert!(!history.run(&mut model, assign(Some(rejected))));
        assert!(history.last_error().is_some());
        assert_eq!(history.revision(), revision);
        assert_eq!(model.elements[0].section, Some(SectionId(0)));
    }
    let mut replacement = model.sections[0].clone();
    replacement.frame_use = Some(FrameSectionUse::Girder);
    assert!(!history.run(&mut model, Box::new(RestoreSection { old: replacement })));
    assert_eq!(model.sections[0].frame_use, Some(FrameSectionUse::Column));
    assert!(history.run(&mut model, assign(None)));
    assert!(history.run(&mut model, assign(Some(SectionId(1)))));
    assert_eq!(
        model.element_section(&model.elements[0]).unwrap().frame_use,
        Some(FrameSectionUse::Girder)
    );
}

#[test]
fn unclassified_floor_and_wall_boundaries_allow_placement_but_not_complete_duplicate() {
    for (vertical, known_column) in [(false, false), (false, true), (true, false)] {
        let mut model = Model::default();
        for (id, [x, y]) in [[0., 0.], [4000., 0.], [4000., 3600.], [0., 3600.]]
            .into_iter()
            .enumerate()
        {
            model.nodes.push(Node {
                id: NodeId(id as u32),
                coord: if vertical { [x, 0., y] } else { [x, y, 0.] },
                restraint: Default::default(),
                story: None,
                support_spring: None,
                mass: None,
            });
            model
                .elements
                .push(frame_edge(id as u32, id as u32, (id as u32 + 1) % 4));
        }
        if known_column {
            let section = SectionId(0);
            model.sections.push(Section {
                frame_use: Some(FrameSectionUse::Column),
                ..Section::zero(section, "C".into())
            });
            model.elements[0].section = Some(section);
        }
        let mut history = UndoStack::default();
        let kind = if vertical {
            SecondaryMemberKind::Post
        } else {
            SecondaryMemberKind::Beam
        };
        let before = model.clone();
        assert!(history.run(&mut model, Box::new(DetectPlacementRegions { kind })));
        assert!(model.elements == before.elements);
        assert!(model.load_cases == before.load_cases);
        let revision = history.revision();
        assert!(!history.run(&mut model, Box::new(DetectPlacementRegions { kind })));
        assert_eq!(history.revision(), revision);
        model.rebuild_assignment_regions().unwrap();
        let (parent, kind, duplicate) = if vertical {
            assert_eq!(model.wall_regions.len(), 1);
            (
                SecondaryParent::Wall(model.wall_regions[0].id),
                SecondaryMemberKind::Post,
                1,
            )
        } else {
            assert_eq!(model.floor_regions.len(), 1);
            (
                SecondaryParent::Floor(model.floor_regions[0].id),
                SecondaryMemberKind::Beam,
                0,
            )
        };
        let anchor = |edge, position| SecondaryMemberAnchor {
            support: SupportMemberId::Primary(ElemId(edge)),
            position,
        };
        let command = |ends| {
            Box::new(PlaceSecondaryMember {
                parent,
                kind,
                ends: SecondaryMemberEnds::Supported(ends),
                section: None,
                name: "試験部材".into(),
            })
        };
        let mut history = UndoStack::default();
        let before = model.clone();
        assert!(!history.run(
            &mut model,
            command([anchor(duplicate, 1.), anchor(duplicate, 0.)])
        ));
        assert!(history.last_error().unwrap().contains("完全に重複"));
        assert!(!history.can_undo());
        assert!(model.eq_ignoring_dofmap(&before));
        let ends = if vertical {
            [anchor(0, 0.5), anchor(2, 0.5)]
        } else {
            [anchor(1, 0.5), anchor(3, 0.5)]
        };
        assert!(
            history.run(&mut model, command(ends)),
            "{:?}",
            history.last_error()
        );
        let member = if vertical {
            model.posts().next()
        } else {
            model.beams().next()
        }
        .unwrap()
        .id;
        let next = model.sections.len() as u32;
        for (offset, usage) in [FrameSectionUse::Girder, kind.section_use()]
            .into_iter()
            .enumerate()
        {
            let id = SectionId(next + offset as u32);
            model.sections.push(Section {
                frame_use: Some(usage),
                ..Section::zero(id, usage.label().into())
            });
        }
        assert!(history.run(
            &mut model,
            Box::new(SetSecondaryMemberSection {
                member,
                section: Some(SectionId(next + 1)),
            })
        ));
        let before = model.clone();
        let revision = history.revision();
        let wrong: Box<dyn EditCommand> = if vertical {
            Box::new(SetWallRegionPostSection {
                region: model.wall_regions[0].id,
                index: 0,
                section: Some(SectionId(next)),
            })
        } else {
            Box::new(SetFloorRegionBeamSection {
                region: model.floor_regions[0].id,
                index: 0,
                section: Some(SectionId(next)),
            })
        };
        assert!(!history.run(&mut model, wrong));
        let reason = history.last_error().unwrap();
        assert!(
            reason.contains(&format!("{member:?}")) && reason.contains("一致しません"),
            "{reason}"
        );
        assert_eq!(history.revision(), revision);
        assert!(model.eq_ignoring_dofmap(&before));
        assert!(!history.run(
            &mut model,
            Box::new(SetSecondaryMemberSection {
                member,
                section: Some(SectionId(next)),
            })
        ));
        assert!(history.last_error().unwrap().contains("一致しません"));
        assert!(model.eq_ignoring_dofmap(&before));
        assert_eq!(history.revision(), revision);
        if vertical {
            let region = model.wall_assignment_regions.regions[0].id;
            assert!(history.run(
                &mut model,
                Box::new(AssignWallPlateToRegion {
                    region,
                    section: None,
                    opening_area: 0.0,
                    opening_weight: 0.0,
                })
            ));
            assert_eq!(model.wall_plates.len(), 1);
        } else {
            let region = model.floor_assignment_regions.regions[0].id;
            assert!(history.run(
                &mut model,
                Box::new(AssignSlabToFloorPlateRegion {
                    region,
                    plate: SlabPlate::default(),
                })
            ));
            assert_eq!(model.slabs.len(), 1);
        }
    }
}
