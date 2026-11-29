use super::*;
use sepika_core::dof::Dof6Mask;
use sepika_core::ids::NodeId;
use sepika_core::ids::*;
use sepika_core::model::MaterialCategory;
use sepika_core::model::{ElementData, ElementKind, EndCondition, ForceRegime, LocalAxis, Node};
use sepika_core::model::{FloorRegion, Slab, SlabPlate, SlabShape};
use smallvec::smallvec;

#[test]
fn restricted_section_batch_is_atomic_and_one_undo_including_unchanged_assignments() {
    let mut model = seeded_model(4, 3);
    let mut setup = UndoStack::new();
    assert!(setup.run(
        &mut model,
        Box::new(AddMaterial {
            name: "鋼材".into(),
            category: MaterialCategory::Steel,
            young: 205000.0,
            poisson: 0.3,
            density: 7.85e-9,
            fc: None,
            fy: Some(235.0),
            strength_factor: None,
            concrete_class: Default::default()
        })
    ));
    for (id, height) in [(0, 400.0), (1, 500.0)] {
        let mut section = sepika_core::section_shape::SectionShape::SteelH {
            root_r: Some(13.0),
            height,
            width: 200.0,
            web_thick: 9.0,
            flange_thick: 16.0,
        }
        .to_section(SectionId(id), format!("断面{id}"));
        section.material = Some(MaterialId(0));
        section.frame_use = Some(sepika_core::model::FrameSectionUse::Girder);
        model.sections.push(section);
    }
    for member in &mut model.elements {
        member.section = Some(SectionId(0));
    }
    let mut stack = UndoStack::new();
    stack.restrict_sections(vec![ElemId(0), ElemId(1)]);
    let baseline = model.clone();
    for children in [
        vec![
            Box::new(SetElementSection {
                elem: ElemId(0),
                section: Some(SectionId(1)),
            }) as Box<dyn EditCommand>,
            Box::new(SetElementSection {
                elem: ElemId(2),
                section: Some(SectionId(1)),
            }),
        ],
        vec![
            Box::new(SetElementSection {
                elem: ElemId(0),
                section: Some(SectionId(1)),
            }) as Box<dyn EditCommand>,
            Box::new(SetNodeCoord {
                node: NodeId(0),
                coord: [0.0, 100.0, 0.0],
            }),
        ],
    ] {
        assert!(!stack.run(
            &mut model,
            Box::new(CompositeCommand {
                label: "拒否する変更".into(),
                children
            })
        ));
        assert!(model.eq_ignoring_dofmap(&baseline));
        assert_eq!(stack.revision(), 0);
    }
    assert!(stack.run(
        &mut model,
        Box::new(CompositeCommand {
            label: "許可した断面割当".into(),
            children: vec![
                Box::new(SetElementSection {
                    elem: ElemId(0),
                    section: Some(SectionId(0))
                }),
                Box::new(SetElementSection {
                    elem: ElemId(1),
                    section: Some(SectionId(1))
                })
            ]
        })
    ));
    assert_eq!(model.elements[1].section, Some(SectionId(1)));
    assert_eq!(stack.revision(), 1);
    stack.undo(&mut model);
    assert!(model.eq_ignoring_dofmap(&baseline));
    assert_eq!(stack.revision(), 2);
    stack.redo(&mut model);
    assert_eq!(model.elements[1].section, Some(SectionId(1)));
    assert_eq!(stack.revision(), 3);
}

/// 参照検証（`crate::refs`）を通すための下地モデル。
/// X 方向 1 m 間隔に節点を `n_nodes` 個並べ、隣どうしを梁 `n_elems` 本でつなぐ。
/// 節点・部材を指す編集コマンドのテストは、参照先が実在するこのモデルから始める。
fn seeded_model(n_nodes: u32, n_elems: u32) -> Model {
    let mut model = Model::default();
    for i in 0..n_nodes {
        model.nodes.push(Node {
            id: NodeId(i),
            coord: [i as f64 * 1000.0, 0.0, 0.0],
            restraint: Dof6Mask::FREE,
            mass: None,
            story: None,
            support_spring: None,
        });
    }
    for i in 0..n_elems {
        model.elements.push(ElementData {
            id: ElemId(i),
            kind: ElementKind::Beam,
            nodes: smallvec![NodeId(i), NodeId(i + 1)],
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
        });
    }
    model
}

/// 4 辺の大梁で閉じた正方形と、床板割当領域 1 面を持つモデル。
fn square_with_region() -> Model {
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
    for (i, (a, b)) in [(0u32, 1u32), (1, 2), (2, 3), (3, 0)]
        .into_iter()
        .enumerate()
    {
        model.elements.push(ElementData {
            id: ElemId(i as u32),
            kind: ElementKind::Beam,
            nodes: smallvec![NodeId(a), NodeId(b)],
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
    model.rebuild_floor_assignment_regions();
    model
}

/// 断面だけを指定した `SlabPlate`（他は既定）。
fn plate_with_section(section: Option<SectionId>) -> SlabPlate {
    SlabPlate {
        section,
        method: sepika_core::model::DistributionMethod::TriTrapezoid,
        ..Default::default()
    }
}

#[test]
fn test_set_node_coord_roundtrip() {
    let mut model = seeded_model(1, 0);
    let mut stack = UndoStack::new();

    let cmd = SetNodeCoord {
        node: NodeId(0),
        coord: [1000.0, 2000.0, 0.0],
    };
    stack.run(&mut model, Box::new(cmd));
    assert_eq!(model.nodes[0].coord, [1000.0, 2000.0, 0.0]);

    stack.undo(&mut model);
    assert_eq!(model.nodes[0].coord, [0.0, 0.0, 0.0]);

    stack.redo(&mut model);
    assert_eq!(model.nodes[0].coord, [1000.0, 2000.0, 0.0]);
}

#[test]
fn test_set_node_coord_invalid_id_is_noop() {
    let mut model = Model::default();
    let mut stack = UndoStack::new();
    stack.run(
        &mut model,
        Box::new(SetNodeCoord {
            node: NodeId(99),
            coord: [1.0, 2.0, 3.0],
        }),
    );
    assert!(!stack.can_undo());
    assert!(model.nodes.is_empty());
}

#[test]
fn test_set_node_restraint_roundtrip() {
    let mut model = seeded_model(1, 0);
    let mut stack = UndoStack::new();

    stack.run(
        &mut model,
        Box::new(SetNodeRestraint {
            node: NodeId(0),
            restraint: Dof6Mask::PINNED,
        }),
    );
    assert_eq!(model.nodes[0].restraint, Dof6Mask::PINNED);

    stack.undo(&mut model);
    assert_eq!(model.nodes[0].restraint, Dof6Mask::FREE);

    stack.redo(&mut model);
    assert_eq!(model.nodes[0].restraint, Dof6Mask::PINNED);
}

#[test]
fn test_set_node_restraint_invalid_id_is_noop() {
    let mut model = Model::default();
    let mut stack = UndoStack::new();
    stack.run(
        &mut model,
        Box::new(SetNodeRestraint {
            node: NodeId(99),
            restraint: Dof6Mask::FIXED,
        }),
    );
    assert!(!stack.can_undo());
    assert!(model.nodes.is_empty());
}

#[test]
fn test_set_node_support_spring_roundtrip() {
    let mut model = seeded_model(1, 0);
    model.nodes[0].restraint = Dof6Mask(0b111110);
    let mut stack = UndoStack::new();

    let spring = [1000.0, 0.0, 0.0, 0.0, 0.0, 0.0];
    stack.run(
        &mut model,
        Box::new(SetNodeSupportSpring {
            node: NodeId(0),
            spring: Some(spring),
        }),
    );
    assert_eq!(model.nodes[0].support_spring, Some(spring));

    stack.undo(&mut model);
    assert_eq!(model.nodes[0].support_spring, None);

    stack.redo(&mut model);
    assert_eq!(model.nodes[0].support_spring, Some(spring));

    stack.run(
        &mut model,
        Box::new(SetNodeSupportSpring {
            node: NodeId(0),
            spring: None,
        }),
    );
    assert_eq!(model.nodes[0].support_spring, None);
    stack.undo(&mut model);
    assert_eq!(model.nodes[0].support_spring, Some(spring));
}

/// 負のばね剛性は物理的に無意味なため 0 にクランプされること。
#[test]
fn test_set_node_support_spring_clamps_negative_to_zero() {
    let mut model = seeded_model(1, 0);
    let mut stack = UndoStack::new();
    stack.run(
        &mut model,
        Box::new(SetNodeSupportSpring {
            node: NodeId(0),
            spring: Some([-1000.0, 500.0, -0.001, 0.0, -1.0, 1.0]),
        }),
    );
    assert_eq!(
        model.nodes[0].support_spring,
        Some([0.0, 500.0, 0.0, 0.0, 0.0, 1.0])
    );
}

#[test]
fn test_set_node_support_spring_invalid_id_is_noop() {
    let mut model = Model::default();
    let mut stack = UndoStack::new();
    stack.run(
        &mut model,
        Box::new(SetNodeSupportSpring {
            node: NodeId(99),
            spring: Some([1.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
        }),
    );
    assert!(!stack.can_undo());
    assert!(model.nodes.is_empty());
}

#[test]
fn test_add_node_roundtrip() {
    for coords in [
        vec![[1000.0, 2000.0, 3000.0]],
        vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]],
    ] {
        let mut model = Model::default();
        let mut stack = UndoStack::new();
        for &coord in &coords {
            stack.run(
                &mut model,
                Box::new(AddNode {
                    coord,
                    restraint: Dof6Mask::FREE,
                }),
            );
        }
        assert_eq!(model.nodes.len(), coords.len());
        for (i, node) in model.nodes.iter().enumerate() {
            assert_eq!(node.id, NodeId(i as u32));
            assert_eq!(node.coord, coords[i]);
        }
        let added = model.nodes.clone();
        stack.undo(&mut model);
        assert_eq!(model.nodes.len(), coords.len() - 1);
        stack.redo(&mut model);
        assert_eq!(model.nodes, added);
    }
}

#[test]
fn test_delete_node_middle_renumbers_and_roundtrips() {
    let mut model = Model::default();
    let mut stack = UndoStack::new();
    for i in 0..3 {
        model.nodes.push(Node {
            id: NodeId(i),
            coord: [i as f64, 0.0, 0.0],
            restraint: Dof6Mask::FREE,
            mass: None,
            story: None,
            support_spring: None,
        });
    }
    model.elements.push(ElementData {
        id: sepika_core::ids::ElemId(0),
        kind: ElementKind::Beam,
        nodes: smallvec![NodeId(0), NodeId(2)],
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
    });

    stack.run(&mut model, Box::new(DeleteNode { id: NodeId(1) }));
    assert_eq!(model.nodes.len(), 2);
    assert_eq!(model.nodes[0].id, NodeId(0));
    assert_eq!(model.nodes[1].id, NodeId(1));
    assert_eq!(model.nodes[1].coord, [2.0, 0.0, 0.0]);
    assert_eq!(model.elements[0].nodes[1], NodeId(1));
    assert!(model.validate().is_ok());

    stack.undo(&mut model);
    assert_eq!(model.nodes.len(), 3);
    for (i, node) in model.nodes.iter().enumerate() {
        assert_eq!(node.id, NodeId(i as u32));
        assert_eq!(node.coord, [i as f64, 0.0, 0.0]);
    }
    assert_eq!(model.elements[0].nodes.to_vec(), vec![NodeId(0), NodeId(2)]);
    assert!(model.validate().is_ok());

    stack.redo(&mut model);
    assert_eq!(model.nodes.len(), 2);
    assert_eq!(model.elements[0].nodes[1], NodeId(1));
    assert!(model.validate().is_ok());
}

#[test]
fn test_delete_node_in_use_is_noop() {
    let mut model = Model::default();
    let mut stack = UndoStack::new();
    model.nodes.push(Node {
        id: NodeId(0),
        coord: [0.0, 0.0, 0.0],
        restraint: Dof6Mask::FREE,
        mass: None,
        story: None,
        support_spring: None,
    });
    model.nodes.push(Node {
        id: NodeId(1),
        coord: [1.0, 0.0, 0.0],
        restraint: Dof6Mask::FREE,
        mass: None,
        story: None,
        support_spring: None,
    });
    model.elements.push(ElementData {
        id: sepika_core::ids::ElemId(0),
        kind: ElementKind::Beam,
        nodes: smallvec![NodeId(0), NodeId(1)],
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
    });

    stack.run(&mut model, Box::new(DeleteNode { id: NodeId(0) }));
    assert_eq!(model.nodes.len(), 2);
    assert!(model.validate().is_ok());
}

#[test]
fn test_add_delete_member_load_roundtrip() {
    use sepika_core::ids::LoadCaseId;
    use sepika_core::model::{LoadCase, MemberLoad, MemberLoadKind};
    let mut model = seeded_model(2, 1);
    model.load_cases.push(LoadCase {
        origin: Default::default(),
        kind: Default::default(),
        id: LoadCaseId(0),
        name: "lc".into(),
        nodal: vec![],
        member: vec![],
    });
    let mut stack = UndoStack::new();
    let load = MemberLoad::manual(
        sepika_core::ids::ElemId(0),
        [0.0, 0.0, -1.0],
        MemberLoadKind::Distributed {
            a: 0.0,
            b: 1000.0,
            w1: 2.0,
            w2: 2.0,
        },
    );
    stack.run(
        &mut model,
        Box::new(AddMemberLoad {
            lc: LoadCaseId(0),
            load: load.clone(),
        }),
    );
    assert_eq!(model.load_cases[0].member.len(), 1);
    assert_eq!(model.load_cases[0].member[0], load);

    stack.undo(&mut model);
    assert_eq!(model.load_cases[0].member.len(), 0);

    stack.redo(&mut model);
    assert_eq!(model.load_cases[0].member.len(), 1);

    stack.run(
        &mut model,
        Box::new(DeleteMemberLoad {
            lc: LoadCaseId(0),
            index: 0,
        }),
    );
    assert_eq!(model.load_cases[0].member.len(), 0);
    stack.undo(&mut model);
    assert_eq!(model.load_cases[0].member.len(), 1);
    assert_eq!(model.load_cases[0].member[0], load);
}

#[test]
fn test_delete_member_undo_preserves_member_load_order() {
    use sepika_core::ids::LoadCaseId;
    use sepika_core::model::{LoadCase, MemberLoad, MemberLoadKind};
    let mk_elem = |id: u32| ElementData {
        id: sepika_core::ids::ElemId(id),
        kind: ElementKind::Beam,
        nodes: smallvec![NodeId(0), NodeId(1)],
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
    };
    let mk_load = |elem: u32, w: f64| {
        MemberLoad::manual(
            sepika_core::ids::ElemId(elem),
            [0.0, 0.0, -1.0],
            MemberLoadKind::Distributed {
                a: 0.0,
                b: 1000.0,
                w1: w,
                w2: w,
            },
        )
    };
    let w1_of = |l: &MemberLoad| match l.kind {
        MemberLoadKind::Distributed { w1, .. } => w1,
        _ => 0.0,
    };

    let mut model = Model {
        elements: vec![mk_elem(0), mk_elem(1), mk_elem(2)],
        ..Default::default()
    };
    model.load_cases.push(LoadCase {
        origin: Default::default(),
        kind: Default::default(),
        id: LoadCaseId(0),
        name: "lc".into(),
        nodal: vec![],
        member: vec![
            mk_load(0, 1.0),
            mk_load(1, 2.0),
            mk_load(2, 3.0),
            mk_load(1, 4.0),
        ],
    });

    let mut stack = UndoStack::new();
    stack.run(&mut model, Box::new(DeleteMember { id: ElemId(1) }));
    let after: Vec<f64> = model.load_cases[0].member.iter().map(w1_of).collect();
    assert_eq!(after, vec![1.0, 3.0]);

    stack.undo(&mut model);
    let restored: Vec<f64> = model.load_cases[0].member.iter().map(w1_of).collect();
    assert_eq!(
        restored,
        vec![1.0, 2.0, 3.0, 4.0],
        "undo は部材荷重の順序を厳密に復元する"
    );
}

#[test]
fn test_add_delete_member_roundtrip() {
    let mut model = seeded_model(2, 0);
    let mut stack = UndoStack::new();
    let elem = ElementData {
        id: sepika_core::ids::ElemId(0),
        kind: ElementKind::Beam,
        nodes: smallvec![NodeId(0), NodeId(1)],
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
    };
    stack.run(&mut model, Box::new(AddMember { elem }));
    assert_eq!(model.elements.len(), 1);
    stack.undo(&mut model);
    assert_eq!(model.elements.len(), 0);
    stack.redo(&mut model);
    assert_eq!(model.elements.len(), 1);
}

#[test]
fn test_add_section_shape_roundtrip() {
    let mut model = Model::default();
    let mut stack = UndoStack::new();
    let shape = sepika_core::section_shape::SectionShape::SteelH {
        root_r: Some(0.0),
        height: 300.0,
        width: 300.0,
        web_thick: 10.0,
        flange_thick: 15.0,
    };
    let cmd = AddSectionShape {
        shape,
        new_id: SectionId(0),
        name: "H-300x300x10x15".into(),
        floor: None,
        frame_use: Some(sepika_core::model::FrameSectionUse::Girder),
    };
    stack.run(&mut model, Box::new(cmd));
    assert_eq!(model.sections.len(), 1);
    assert_eq!(model.sections[0].id, SectionId(0));
    assert_eq!(
        model.sections[0].frame_use,
        Some(sepika_core::model::FrameSectionUse::Girder)
    );

    stack.undo(&mut model);
    assert_eq!(model.sections.len(), 0);

    stack.redo(&mut model);
    assert_eq!(model.sections.len(), 1);
    assert_eq!(model.sections[0].id, SectionId(0));
}

#[test]
fn surface_radius_edit_preserves_properties_and_undo() {
    use sepika_core::section_shape::SectionShape;
    for shape in [
        SectionShape::SteelH {
            height: 400.0,
            width: 200.0,
            web_thick: 8.0,
            flange_thick: 13.0,
            root_r: None,
        },
        SectionShape::SteelBox {
            height: 400.0,
            width: 300.0,
            thick: 12.0,
            horizontal_thick: 12.0,
            corner_r: None,
        },
        SectionShape::CftBox {
            height: 400.0,
            width: 300.0,
            thick: 12.0,
            horizontal_thick: 12.0,
            corner_r: None,
        },
    ] {
        let mut model = Model::default();
        let mut section = sepika_core::model::Section {
            area: 123.0,
            iy: 456.0,
            iz: 789.0,
            j: 321.0,
            shape: Some(shape),
            ..sepika_core::model::Section::zero(SectionId(0), "フィレット半径・角R編集".into())
        };
        section.material = Some(MaterialId(3));
        section.steel_material = Some(MaterialId(4));
        section.floor = Some("2F".into());
        let old = section.clone();
        model.sections.push(section);
        let mut stack = UndoStack::new();
        let radii = if matches!(old.shape, Some(SectionShape::SteelH { .. })) {
            vec![Some(20.0), Some(0.0), None]
        } else {
            vec![Some(20.0), Some(0.0)]
        };
        let edits = radii.len();
        for radius_mm in radii {
            stack.run(
                &mut model,
                Box::new(SetSectionSurfaceRadius {
                    section: SectionId(0),
                    radius_mm,
                }),
            );
            let current = &model.sections[0];
            assert_eq!(
                (
                    current.area,
                    current.iy,
                    current.iz,
                    current.j,
                    current.material,
                    current.steel_material,
                    &current.floor
                ),
                (
                    old.area,
                    old.iy,
                    old.iz,
                    old.j,
                    old.material,
                    old.steel_material,
                    &old.floor
                )
            );
            let expected = current.shape.clone();
            stack.undo(&mut model);
            stack.redo(&mut model);
            assert_eq!(model.sections[0].shape, expected);
        }
        for radius_mm in [Some(-1.0), Some(151.0), Some(f64::NAN), Some(f64::INFINITY)] {
            let before = model.sections[0].shape.clone();
            SetSectionSurfaceRadius {
                section: SectionId(0),
                radius_mm,
            }
            .apply(&mut model);
            assert_eq!(model.sections[0].shape, before);
        }
        for _ in 0..edits {
            stack.undo(&mut model);
        }
        assert_eq!(model.sections[0].shape, old.shape);
    }
}

#[test]
fn radius_edit_updates_only_shape_properties_and_restores_basis() {
    use sepika_core::model::PropertyBasis;
    use sepika_core::section_shape::SectionShape;
    for shape in [
        SectionShape::SteelH {
            height: 400.0,
            width: 200.0,
            web_thick: 9.0,
            flange_thick: 12.0,
            root_r: Some(0.0),
        },
        SectionShape::SteelBox {
            height: 400.0,
            width: 300.0,
            thick: 12.0,
            horizontal_thick: 12.0,
            corner_r: Some(0.0),
        },
        SectionShape::CftBox {
            height: 400.0,
            width: 300.0,
            thick: 12.0,
            horizontal_thick: 12.0,
            corner_r: Some(0.0),
        },
    ] {
        let mut section = shape.to_section(SectionId(0), "C1".into());
        section.material = Some(MaterialId(2));
        section.rebar_material = Some(MaterialId(3));
        section.shear_rebar_material = Some(MaterialId(4));
        section.steel_material = Some(MaterialId(5));
        section.floor = Some("2F".into());
        section.frame_use = Some(sepika_core::model::FrameSectionUse::Column);
        let original = section.clone();
        let mut model = Model::default();
        model.sections.push(section);
        let mut stack = UndoStack::new();
        assert!(stack.run(
            &mut model,
            Box::new(SetSectionField {
                id: SectionId(0),
                field: SectionField::Area,
                value: 123.0
            })
        ));
        let direct = model.sections[0].clone();
        assert_eq!(direct.property_basis.area, PropertyBasis::Supplied);
        assert_eq!(direct.property_basis.iy, PropertyBasis::Shape);
        assert!(stack.run(
            &mut model,
            Box::new(SetSectionSurfaceRadius {
                section: SectionId(0),
                radius_mm: Some(20.0)
            })
        ));
        let changed = model.sections[0].clone();
        let expected = changed
            .shape
            .as_ref()
            .unwrap()
            .rounded_steel_properties()
            .unwrap()
            .unwrap();
        assert_eq!(changed.area, 123.0);
        assert_eq!(changed.iy, expected.iy);
        assert_eq!(changed.iz, expected.iz);
        assert_eq!(changed.property_basis, direct.property_basis);
        assert_eq!(changed.material, original.material);
        assert_eq!(changed.rebar_material, original.rebar_material);
        assert_eq!(changed.shear_rebar_material, original.shear_rebar_material);
        assert_eq!(changed.steel_material, original.steel_material);
        assert_eq!(changed.floor, original.floor);
        assert_eq!(changed.frame_use, original.frame_use);
        if matches!(
            changed.shape,
            Some(SectionShape::SteelBox { .. } | SectionShape::CftBox { .. })
        ) {
            assert!(!stack.run(
                &mut model,
                Box::new(SetSectionSurfaceRadius {
                    section: SectionId(0),
                    radius_mm: None
                })
            ));
            assert_eq!(model.sections[0], changed);
            stack.undo(&mut model);
            assert_eq!(model.sections[0], direct);
            stack.undo(&mut model);
            assert_eq!(model.sections[0], original);
            stack.redo(&mut model);
            stack.redo(&mut model);
            assert_eq!(model.sections[0], changed);
        } else {
            assert!(stack.run(
                &mut model,
                Box::new(SetSectionSurfaceRadius {
                    section: SectionId(0),
                    radius_mm: None,
                })
            ));
            let unknown = model.sections[0].clone();
            assert_eq!(unknown.area, 123.0);
            assert_eq!(unknown.resolved_area().unwrap(), 123.0);
            assert_eq!(unknown.property_basis.area, PropertyBasis::Supplied);
            assert_eq!(unknown.property_basis.iy, PropertyBasis::PendingShape);
            assert_eq!(unknown.property_basis.iz, PropertyBasis::PendingShape);
            match unknown.shape.as_ref().unwrap() {
                SectionShape::SteelH { root_r, .. } => {
                    assert_eq!(*root_r, None);
                    assert_eq!(unknown.property_basis.j, PropertyBasis::Shape);
                    assert_eq!(
                        unknown.resolved_j().unwrap(),
                        original.resolved_j().unwrap()
                    );
                }
                _ => unreachable!(),
            }
            let reason = unknown.ensure_properties_resolved().unwrap_err();
            assert!(reason.contains("未算定"), "{reason}");
            stack.undo(&mut model);
            assert_eq!(model.sections[0], changed);
            stack.redo(&mut model);
            assert_eq!(model.sections[0], unknown);
            stack.undo(&mut model);
            assert_eq!(model.sections[0], changed);
            stack.undo(&mut model);
            assert_eq!(model.sections[0], direct);
            stack.undo(&mut model);
            assert_eq!(model.sections[0], original);
            stack.redo(&mut model);
            stack.redo(&mut model);
            assert_eq!(model.sections[0], changed);
        }
        let expected = changed.with_surface_radius(Some(25.0)).unwrap();
        assert!(stack.run(
            &mut model,
            Box::new(EditSectionShape {
                section: SectionId(0),
                new_shape: expected.shape.clone().unwrap(),
                frame_use: changed.frame_use,
            })
        ));
        assert_eq!(model.sections[0], expected);
        assert_eq!(model.sections[0].area, 123.0);
        stack.undo(&mut model);
        assert_eq!(model.sections[0], changed);
    }
}

#[test]
fn test_edit_section_shape_roundtrip() {
    let mut model = Model::default();
    let mut stack = UndoStack::new();

    let shape1 = sepika_core::section_shape::SectionShape::SteelH {
        root_r: Some(0.0),
        height: 300.0,
        width: 300.0,
        web_thick: 10.0,
        flange_thick: 15.0,
    };
    let mut sec = shape1.to_section(SectionId(0), "H-300".into());
    sec.frame_use = Some(sepika_core::model::FrameSectionUse::Girder);
    let area_h = sec.area;
    model.sections.push(sec);

    let shape2 = sepika_core::section_shape::SectionShape::SteelBox {
        height: 200.0,
        width: 200.0,
        thick: 12.0,
        horizontal_thick: 12.0,
        corner_r: Some(0.0),
    };
    let cmd = EditSectionShape {
        section: SectionId(0),
        new_shape: shape2,
        frame_use: Some(sepika_core::model::FrameSectionUse::Girder),
    };
    stack.run(&mut model, Box::new(cmd));
    assert!((model.sections[0].area - 9024.0).abs() < 1.0);

    stack.undo(&mut model);
    assert!((model.sections[0].area - area_h).abs() < 1.0);

    stack.redo(&mut model);
    assert!((model.sections[0].area - 9024.0).abs() < 1.0);
}

#[test]
fn test_edit_section_shape_rejects_use_change_for_references() {
    let shape = sepika_core::section_shape::SectionShape::SteelBox {
        height: 200.0,
        width: 200.0,
        thick: 12.0,
        horizontal_thick: 12.0,
        corner_r: Some(0.0),
    };
    let mut model = Model::default();
    let mut section = shape.to_section(SectionId(0), "S".into());
    section.frame_use = Some(sepika_core::model::FrameSectionUse::Girder);
    model.sections.push(section);
    model.elements.push(ElementData {
        id: ElemId(0),
        kind: ElementKind::Beam,
        nodes: smallvec![NodeId(0), NodeId(1)],
        section: Some(SectionId(0)),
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
    let old = model.sections[0].clone();
    let mut stack = UndoStack::new();
    assert!(!stack.run(
        &mut model,
        Box::new(EditSectionShape {
            section: SectionId(0),
            new_shape: shape.clone(),
            frame_use: Some(sepika_core::model::FrameSectionUse::Brace),
        }),
    ));
    assert_eq!(model.sections[0], old);

    model.elements.clear();
    model.sections[0].frame_use = Some(sepika_core::model::FrameSectionUse::Beam);
    model
        .unassigned_beams
        .push(sepika_core::model::SecondaryMember {
            display_local_axis: None,
            id: sepika_core::ids::SecondaryMemberId(0),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            gravity_end_shares: None,
            kind: sepika_core::model::SecondaryMemberKind::Beam,
            ends: sepika_core::model::SecondaryMemberEnds::Detached([[0.0; 3], [1.0, 0.0, 0.0]]),
            section: Some(SectionId(0)),
            name: "B1".into(),
        });
    for new_shape in [
        sepika_core::section_shape::SectionShape::CftBox {
            corner_r: Some(0.0),
            height: 400.0,
            width: 400.0,
            thick: 16.0,
            horizontal_thick: 16.0,
        },
        sepika_core::section_shape::SectionShape::CftPipe {
            outer_dia: 400.0,
            thick: 16.0,
        },
    ] {
        assert!(EditSectionShape {
            section: SectionId(0),
            new_shape,
            frame_use: None,
        }
        .apply(&mut model)
        .is_noop());
    }
    assert!(!stack.run(
        &mut model,
        Box::new(EditSectionShape {
            section: SectionId(0),
            new_shape: shape,
            frame_use: None,
        }),
    ));
    assert_eq!(
        model.sections[0].frame_use,
        Some(sepika_core::model::FrameSectionUse::Beam)
    );
}

#[test]
fn editing_a_wall_section_preserves_its_wall_reference() {
    use sepika_core::section_shape::SectionShape;
    let old_shape = SectionShape::RcWall {
        thickness: 180.0,
        pwh_ratio: None,
        pwv_ratio: None,
        ps: 0.0,
    };
    let new_shape = SectionShape::RcWall {
        thickness: 220.0,
        pwh_ratio: None,
        pwv_ratio: None,
        ps: 0.0,
    };
    let mut model = Model::default();
    model.sections.push(sepika_core::model::Section {
        frame_use: Some(sepika_core::model::FrameSectionUse::Wall),
        ..old_shape.to_section(SectionId(0), "W".into())
    });
    model.elements.push(ElementData {
        id: ElemId(0),
        kind: ElementKind::Wall,
        nodes: smallvec![],
        section: Some(SectionId(0)),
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

    assert!(!EditSectionShape {
        section: SectionId(0),
        new_shape: new_shape.clone(),
        frame_use: Some(sepika_core::model::FrameSectionUse::Wall),
    }
    .apply(&mut model)
    .is_noop());
    assert_eq!(model.sections[0].shape, Some(new_shape));
}

#[test]
fn test_edit_section_shape_rejects_cft_for_non_target_element_reference() {
    for kind in [
        ElementKind::Wall,
        ElementKind::PanelZone,
        ElementKind::NodalSpring,
        ElementKind::Damper,
    ] {
        let old_shape = sepika_core::section_shape::SectionShape::SteelBox {
            height: 200.0,
            width: 200.0,
            thick: 12.0,
            horizontal_thick: 12.0,
            corner_r: Some(0.0),
        };
        let new_shape = sepika_core::section_shape::SectionShape::CftBox {
            corner_r: Some(0.0),
            height: 400.0,
            width: 400.0,
            thick: 16.0,
            horizontal_thick: 16.0,
        };
        let mut model = Model::default();
        let mut section = old_shape.to_section(SectionId(0), "S".into());
        section.frame_use = Some(sepika_core::model::FrameSectionUse::Column);
        model.sections.push(section);
        model.elements.push(ElementData {
            id: ElemId(0),
            kind,
            nodes: smallvec![],
            section: Some(SectionId(0)),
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

        assert!(EditSectionShape {
            section: SectionId(0),
            new_shape,
            frame_use: Some(sepika_core::model::FrameSectionUse::Column),
        }
        .apply(&mut model)
        .is_noop());
        assert_eq!(model.sections[0].shape, Some(old_shape));
    }
}

#[test]
fn test_duplicate_section_for_member_roundtrip() {
    let mut model = seeded_model(2, 0);
    let mut stack = UndoStack::new();

    let shape = sepika_core::section_shape::SectionShape::SteelH {
        root_r: Some(0.0),
        height: 300.0,
        width: 300.0,
        web_thick: 10.0,
        flange_thick: 15.0,
    };
    let mut sec = shape.to_section(SectionId(0), "H-300".into());
    sec.frame_use = Some(sepika_core::model::FrameSectionUse::Girder);
    model.sections.push(sec);

    model.elements.push(ElementData {
        id: ElemId(0),
        kind: ElementKind::Beam,
        nodes: smallvec![NodeId(0), NodeId(1)],
        section: Some(SectionId(0)),
        local_axis: LocalAxis {
            ref_vector: [1.0, 0.0, 0.0],
        },
        end_cond: [EndCondition::Fixed, EndCondition::Fixed],
        force_regime: ForceRegime::default(),
        rigid_zone: Default::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    });

    let cmd = DuplicateSectionForMember { member: ElemId(0) };
    stack.run(&mut model, Box::new(cmd));
    assert_eq!(model.sections.len(), 2);
    assert_eq!(model.elements[0].section, Some(SectionId(1)));

    stack.undo(&mut model);
    assert_eq!(model.sections.len(), 1);
    assert_eq!(model.elements[0].section, Some(SectionId(0)));

    stack.redo(&mut model);
    assert_eq!(model.sections.len(), 2);
    assert_eq!(model.elements[0].section, Some(SectionId(1)));
    assert_eq!(model.sections[0].frame_use, model.sections[1].frame_use);
}

#[test]
fn test_edit_section_shape_invalid_id_noop() {
    let mut model = Model::default();
    let mut stack = UndoStack::new();

    let shape = sepika_core::section_shape::SectionShape::SteelBox {
        height: 200.0,
        width: 200.0,
        thick: 12.0,
        horizontal_thick: 12.0,
        corner_r: Some(0.0),
    };
    let cmd = EditSectionShape {
        section: SectionId(99),
        new_shape: shape,
        frame_use: Some(sepika_core::model::FrameSectionUse::Girder),
    };
    stack.run(&mut model, Box::new(cmd));
    assert!(!stack.can_undo());
    assert!(model.sections.is_empty());
}

#[test]
fn test_duplicate_section_no_section_noop() {
    let mut model = seeded_model(2, 0);
    let mut stack = UndoStack::new();

    model.elements.push(ElementData {
        id: ElemId(0),
        kind: ElementKind::Beam,
        nodes: smallvec![NodeId(0), NodeId(1)],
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
    });

    let cmd = DuplicateSectionForMember { member: ElemId(0) };
    stack.run(&mut model, Box::new(cmd));
    assert!(!stack.can_undo());
}

/// 形状を持たない最小の断面（材料参照の検証用）。
fn bare_section(id: SectionId, material: Option<MaterialId>) -> sepika_core::model::Section {
    sepika_core::model::Section {
        frame_use: Some(sepika_core::model::FrameSectionUse::Girder),
        id,
        name: format!("S{}", id.0),
        area: 100.0,
        iy: 1.0,
        iz: 1.0,
        j: 1.0,
        depth: 10.0,
        width: 10.0,
        as_y: 80.0,
        as_z: 80.0,
        floor: None,
        panel_thickness: None,
        thickness: None,
        shape: None,
        material,
        rebar_material: None,
        shear_rebar_material: None,
        steel_material: None,
        property_basis: Default::default(),
    }
}

#[test]
fn test_delete_member_middle_renumbers_and_roundtrips() {
    use sepika_core::ids::LoadCaseId;
    use sepika_core::model::{LoadCase, MemberLoad, MemberLoadKind};
    let mut model = seeded_model(3, 2);
    model.load_cases.push(LoadCase {
        origin: Default::default(),
        kind: Default::default(),
        id: LoadCaseId(0),
        name: "lc".into(),
        nodal: vec![],
        member: vec![
            MemberLoad::manual(
                ElemId(0),
                [0.0, 0.0, -1.0],
                MemberLoadKind::Point { a: 500.0, p: 1.0 },
            ),
            MemberLoad::manual(
                ElemId(1),
                [0.0, 0.0, -1.0],
                MemberLoadKind::Point { a: 500.0, p: 2.0 },
            ),
        ],
    });
    let before = model.clone();
    let mut stack = UndoStack::new();

    stack.run(&mut model, Box::new(DeleteMember { id: ElemId(0) }));
    assert_eq!(model.elements.len(), 1);
    assert_eq!(model.elements[0].id, ElemId(0));
    assert!(model.validate().is_ok());
    assert_eq!(model.load_cases[0].member.len(), 1);
    assert_eq!(model.load_cases[0].member[0].elem, ElemId(0));

    stack.undo(&mut model);
    assert!(model.eq_ignoring_dofmap(&before));
    assert!(model.validate().is_ok());
}

#[test]
fn test_delete_section_in_use_is_noop_and_renumbers() {
    use sepika_core::{model::FrameSectionUse, section_shape::SectionShape};
    for referenced in [false, true] {
        let mut model = if referenced {
            seeded_model(3, 2)
        } else {
            Model::default()
        };
        if referenced {
            for i in 0..2u32 {
                model.sections.push(bare_section(SectionId(i), None));
            }
            model.elements[0].section = Some(SectionId(1));
        } else {
            model.sections.push(
                SectionShape::SteelH {
                    root_r: Some(0.0),
                    height: 300.0,
                    width: 300.0,
                    web_thick: 10.0,
                    flange_thick: 15.0,
                }
                .to_section(SectionId(0), "H-300".into()),
            );
            model.sections[0].frame_use = Some(FrameSectionUse::Girder);
        }
        let mut stack = UndoStack::new();
        if referenced {
            stack.run(&mut model, Box::new(DeleteSection { id: SectionId(1) }));
            assert_eq!(model.sections.len(), 2);
        }
        let before = model.clone();
        stack.run(&mut model, Box::new(DeleteSection { id: SectionId(0) }));
        assert_eq!(model.sections.len(), usize::from(referenced));
        if referenced {
            assert_eq!(model.sections[0].id, SectionId(0));
            assert_eq!(model.elements[0].section, Some(SectionId(0)));
        }
        assert!(model.validate().is_ok());
        stack.undo(&mut model);
        assert!(model.eq_ignoring_dofmap(&before));
        stack.redo(&mut model);
        assert_eq!(model.sections.len(), usize::from(referenced));
        if referenced {
            assert_eq!(model.sections[0].id, SectionId(0));
            assert_eq!(model.elements[0].section, Some(SectionId(0)));
        }
    }
}

/// 二次部材小梁（`SecondaryMember::section`）が参照する断面は削除ガードで守られ、
/// 別断面の削除では参照が繰り上がって追随する（断面参照が陳腐化しない）。
#[test]
fn test_delete_section_referenced_by_beam() {
    use sepika_core::ids::WallPlateId;
    use sepika_core::model::{SecondaryMember, SecondaryMemberKind, WallPlate, WallPlateShape};
    let mut model = seeded_model(4, 0);
    for i in 0..2u32 {
        let mut section = bare_section(SectionId(i), None);
        section.frame_use = Some(sepika_core::model::FrameSectionUse::Beam);
        model.sections.push(section);
    }
    let mut region = sepika_core::model::FloorRegion::new(
        FloorRegionId(0),
        vec![NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
    );
    region.secondary_beams = vec![SecondaryMember {
        display_local_axis: None,
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        gravity_end_shares: None,
        id: sepika_core::ids::SecondaryMemberId(0),
        kind: SecondaryMemberKind::Beam,
        ends: sepika_core::model::SecondaryMemberEnds::Detached([
            [0.0, 0.0, 0.0],
            [1000.0, 0.0, 0.0],
        ]),
        section: Some(SectionId(1)),
        name: "SB1".to_string(),
    }];
    model.floor_regions.push(region);

    let mut stack = UndoStack::new();

    stack.run(&mut model, Box::new(DeleteSection { id: SectionId(1) }));
    assert_eq!(model.sections.len(), 2, "小梁参照中の断面は削除されない");

    let mut wall = bare_section(SectionId(2), None);
    wall.frame_use = Some(sepika_core::model::FrameSectionUse::Wall);
    model.sections.push(wall);
    model.wall_plates.push(WallPlate {
        src_wall_detailing_confirmed: false,
        src_steel_plate: None,
        dl_support: None,
        self_weight_shares: Vec::new(),
        id: WallPlateId(0),
        shape: WallPlateShape::Enclosed,
        section: Some(SectionId(2)),
        opening_area: 0.0,
        opening_weight: 0.0,
        openings: Vec::new(),
        loads: Vec::new(),
        slit: Default::default(),
    });

    stack.run(&mut model, Box::new(DeleteSection { id: SectionId(0) }));
    assert_eq!(model.sections.len(), 2);
    assert_eq!(
        model.floor_regions[0].secondary_beams[0].section,
        Some(SectionId(0)),
        "小梁の断面参照が繰り上がりに追随"
    );
    assert_eq!(model.wall_plates[0].section, Some(SectionId(1)));
}

#[test]
fn test_add_delete_material_roundtrip() {
    let mut model = Model::default();
    let mut stack = UndoStack::new();
    stack.run(
        &mut model,
        Box::new(AddMaterial {
            name: "SN400B".into(),
            category: MaterialCategory::Steel,
            young: 205000.0,
            poisson: 0.3,
            density: 7.85e-9,
            fc: None,
            fy: Some(235.0),
            strength_factor: None,
            concrete_class: Default::default(),
        }),
    );
    assert_eq!(model.materials.len(), 1);
    assert_eq!(model.materials[0].id, MaterialId(0));
    assert!(model.validate().is_ok());

    stack.undo(&mut model);
    assert_eq!(model.materials.len(), 0);
    stack.redo(&mut model);
    assert_eq!(model.materials.len(), 1);
}

#[test]
fn test_delete_material_in_use_is_noop() {
    let mut model = seeded_model(3, 2);
    let mut stack = UndoStack::new();
    stack.run(
        &mut model,
        Box::new(AddMaterial {
            name: "SN400B".into(),
            category: MaterialCategory::Steel,
            young: 205000.0,
            poisson: 0.3,
            density: 7.85e-9,
            fc: None,
            fy: Some(235.0),
            strength_factor: None,
            concrete_class: Default::default(),
        }),
    );
    model
        .sections
        .push(bare_section(SectionId(0), Some(MaterialId(0))));
    stack.run(&mut model, Box::new(DeleteMaterial { id: MaterialId(0) }));
    assert_eq!(model.materials.len(), 1, "使用中の材料は削除できない");
}

#[test]
fn test_delete_material_middle_renumbers() {
    let mut model = seeded_model(3, 2);
    let mut stack = UndoStack::new();
    for name in ["A", "B"] {
        stack.run(
            &mut model,
            Box::new(AddMaterial {
                name: name.into(),
                category: MaterialCategory::Steel,
                young: 1.0,
                poisson: 0.3,
                density: 0.0,
                fc: None,
                fy: None,
                strength_factor: None,
                concrete_class: Default::default(),
            }),
        );
    }
    model
        .sections
        .push(bare_section(SectionId(0), Some(MaterialId(1))));
    let before = model.clone();
    stack.run(&mut model, Box::new(DeleteMaterial { id: MaterialId(0) }));
    assert_eq!(model.materials.len(), 1);
    assert_eq!(model.materials[0].name, "B");
    assert_eq!(model.sections[0].material, Some(MaterialId(0)));
    assert!(model.validate().is_ok());
    stack.undo(&mut model);
    assert!(model.eq_ignoring_dofmap(&before));
}

/// 断面の材料割当は 4 つの役割それぞれで往復し、undo で元へ戻る。
/// 材料は断面が持つため、この経路が材料割当の唯一の入口になる。
#[test]
fn test_set_section_material_roundtrip_for_every_role() {
    use crate::{SectionMaterialRole, SetSectionMaterial};

    let mut model = seeded_model(3, 2);
    model.sections.push(bare_section(SectionId(0), None));
    for name in ["Fc24", "SD345"] {
        stack_add_material(&mut model, name);
    }
    let mut stack = UndoStack::new();

    let slot = |m: &sepika_core::model::Model, role: SectionMaterialRole| match role {
        SectionMaterialRole::Main => m.sections[0].material,
        SectionMaterialRole::Rebar => m.sections[0].rebar_material,
        SectionMaterialRole::ShearRebar => m.sections[0].shear_rebar_material,
        SectionMaterialRole::Steel => m.sections[0].steel_material,
    };
    for role in [
        SectionMaterialRole::Main,
        SectionMaterialRole::Rebar,
        SectionMaterialRole::ShearRebar,
        SectionMaterialRole::Steel,
    ] {
        assert_eq!(slot(&model, role), None, "{role:?} の初期値は未割当");
        stack.run(
            &mut model,
            Box::new(SetSectionMaterial {
                section: SectionId(0),
                role,
                material: Some(MaterialId(1)),
            }),
        );
        assert_eq!(
            slot(&model, role),
            Some(MaterialId(1)),
            "{role:?} を割り当てる"
        );
        for other in [
            SectionMaterialRole::Main,
            SectionMaterialRole::Rebar,
            SectionMaterialRole::ShearRebar,
            SectionMaterialRole::Steel,
        ] {
            if other != role {
                assert_eq!(slot(&model, other), None, "{other:?} は変わらない");
            }
        }
        assert!(model.validate().is_ok(), "{:?}", model.validate());
        stack.undo(&mut model);
        assert_eq!(slot(&model, role), None, "{role:?} の undo で未割当へ戻る");
    }
}

/// 存在しない断面を指す割当は Noop（モデルを壊さない）。
#[test]
fn test_set_section_material_on_missing_section_is_noop() {
    use crate::{SectionMaterialRole, SetSectionMaterial};

    let mut model = seeded_model(3, 2);
    model.sections.push(bare_section(SectionId(0), None));
    stack_add_material(&mut model, "Fc24");
    let before = model.clone();
    let mut stack = UndoStack::new();
    stack.run(
        &mut model,
        Box::new(SetSectionMaterial {
            section: SectionId(9),
            role: SectionMaterialRole::Main,
            material: Some(MaterialId(0)),
        }),
    );
    assert!(
        model.eq_ignoring_dofmap(&before),
        "存在しない断面への割当は無視する"
    );
}

/// 床への断面割当は往復し、実在しない断面の指定は Noop になる。
#[test]
fn test_set_slab_section_roundtrip() {
    use crate::{AssignSlabToFloorPlateRegion, SetSlabSection};

    let mut model = square_with_region();
    model.sections.push(bare_section(SectionId(0), None));
    model.sections[0].frame_use = Some(sepika_core::model::FrameSectionUse::Slab);
    let region = model.floor_assignment_regions.regions[0].id;
    let mut stack = UndoStack::new();
    assert!(stack.run(
        &mut model,
        Box::new(AssignSlabToFloorPlateRegion {
            region,
            plate: plate_with_section(None),
        }),
    ));
    let slab = sepika_core::ids::SlabId(0);

    assert!(stack.run(
        &mut model,
        Box::new(SetSlabSection {
            id: slab,
            section: Some(SectionId(0)),
        }),
    ));
    assert_eq!(model.slabs[0].section(), Some(SectionId(0)));
    stack.undo(&mut model);
    assert_eq!(model.slabs[0].section(), None, "undo で未割当へ戻る");

    assert!(!stack.run(
        &mut model,
        Box::new(SetSlabSection {
            id: slab,
            section: Some(SectionId(9)),
        }),
    ));
    assert_eq!(model.slabs[0].section(), None);
    assert!(model.validate().is_ok(), "{:?}", model.validate());
}

/// 床が参照する断面は削除できず、断面の削除で床の参照が繰り上がる。
///
/// 床は断面から板厚と自重を解決するため、断面が消えると床の重量が算定できなくなる。
/// 部材・小梁と同じく削除ガードと ID 繰り上げの対象にする。
#[test]
fn test_slab_section_reference_is_guarded_and_shifted() {
    use crate::{AssignSlabToFloorPlateRegion, DeleteSection};

    let mut model = square_with_region();
    for i in 0..2u32 {
        model.sections.push(bare_section(SectionId(i), None));
    }
    model.sections[1].frame_use = Some(sepika_core::model::FrameSectionUse::Slab);
    let region = model.floor_assignment_regions.regions[0].id;
    let mut stack = UndoStack::new();
    assert!(stack.run(
        &mut model,
        Box::new(AssignSlabToFloorPlateRegion {
            region,
            plate: plate_with_section(Some(SectionId(1))),
        }),
    ));

    assert!(
        !stack.run(&mut model, Box::new(DeleteSection { id: SectionId(1) })),
        "床が参照する断面は削除できない"
    );

    assert!(stack.run(&mut model, Box::new(DeleteSection { id: SectionId(0) })));
    assert_eq!(
        model.slabs[0].section(),
        Some(SectionId(0)),
        "参照が繰り上がる"
    );
    assert!(model.validate().is_ok(), "{:?}", model.validate());

    stack.undo(&mut model);
    assert_eq!(model.slabs[0].section(), Some(SectionId(1)), "undo で戻る");
    assert!(model.validate().is_ok(), "{:?}", model.validate());
}

/// 実在しない ID を指す割当は Noop（`Model::validate` が落ちるモデルを作らない）。
/// 参照の存在は書き込む側で確かめる（`crate::refs` の規約）。
#[test]
fn test_commands_reject_dangling_references() {
    use crate::{
        AddMember, AddMemberLoad, AddNodalLoad, SectionMaterialRole, SetElementSection,
        SetSectionMaterial,
    };
    use sepika_core::ids::LoadCaseId;
    use sepika_core::model::{LoadCase, LoadCaseKind, MemberLoad, MemberLoadKind, NodalLoad};

    let mut model = seeded_model(3, 2);
    model.sections.push(bare_section(SectionId(0), None));
    stack_add_material(&mut model, "Fc24");
    model.load_cases.push(LoadCase {
        origin: Default::default(),
        id: LoadCaseId(0),
        name: "L".into(),
        kind: LoadCaseKind::Dead,
        nodal: Vec::new(),
        member: Vec::new(),
    });
    let before = model.clone();
    let mut stack = UndoStack::new();

    let new_elem = |id: u32, nodes: smallvec::SmallVec<[NodeId; 8]>, section| ElementData {
        id: ElemId(id),
        kind: ElementKind::Beam,
        nodes,
        section,
        local_axis: LocalAxis {
            ref_vector: [1.0, 0.0, 0.0],
        },
        end_cond: [EndCondition::Fixed, EndCondition::Fixed],
        force_regime: ForceRegime::default(),
        rigid_zone: Default::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    };

    let cases: Vec<(&str, Box<dyn crate::EditCommand>)> = vec![
        (
            "存在しない材料",
            Box::new(SetSectionMaterial {
                section: SectionId(0),
                role: SectionMaterialRole::Main,
                material: Some(MaterialId(9)),
            }),
        ),
        (
            "存在しない断面",
            Box::new(SetElementSection {
                elem: ElemId(0),
                section: Some(SectionId(9)),
            }),
        ),
        (
            "存在しない節点を端部に持つ部材",
            Box::new(AddMember {
                elem: new_elem(2, smallvec![NodeId(0), NodeId(9)], None),
            }),
        ),
        (
            "末尾でない ID の部材",
            Box::new(AddMember {
                elem: new_elem(7, smallvec![NodeId(0), NodeId(1)], None),
            }),
        ),
        (
            "存在しない断面を指す部材",
            Box::new(AddMember {
                elem: new_elem(2, smallvec![NodeId(0), NodeId(1)], Some(SectionId(9))),
            }),
        ),
        (
            "存在しない節点への節点荷重",
            Box::new(AddNodalLoad {
                lc: LoadCaseId(0),
                load: NodalLoad {
                    node: NodeId(9),
                    values: [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                    name: String::new(),
                    source: sepika_core::model::LoadSource::Manual,
                },
            }),
        ),
        (
            "存在しない部材への部材荷重",
            Box::new(AddMemberLoad {
                lc: LoadCaseId(0),
                load: MemberLoad::manual(
                    ElemId(9),
                    [0.0, 0.0, -1.0],
                    MemberLoadKind::Distributed {
                        a: 0.0,
                        b: 1000.0,
                        w1: 1.0,
                        w2: 1.0,
                    },
                ),
            }),
        ),
    ];
    for (what, cmd) in cases {
        assert!(!stack.run(&mut model, cmd), "{what}: 適用されてしまった");
        assert!(
            model.eq_ignoring_dofmap(&before),
            "{what}: モデルが変更されている"
        );
    }
    assert!(model.validate().is_ok(), "{:?}", model.validate());
    assert!(!stack.can_undo(), "Noop は undo 履歴へ積まない");
}

/// 割当領域が無い・断面が実在しない指定は Noop（モデルを壊さない）。
#[test]
fn test_assign_slab_rejects_dangling_refs() {
    use crate::{AssignSlabToFloorPlateRegion, SetFloorPlateRegionNoPlate, UnsetFloorPlateRegion};

    let mut model = square_with_region();
    let region = model.floor_assignment_regions.regions[0].id;
    let before = model.clone();
    let mut stack = UndoStack::new();

    let cases: Vec<(&str, Box<dyn crate::EditCommand>)> = vec![
        (
            "存在しない割当領域",
            Box::new(AssignSlabToFloorPlateRegion {
                region: sepika_core::ids::FloorPlateAssignmentRegionId(999),
                plate: plate_with_section(None),
            }),
        ),
        (
            "存在しない断面を指す割当",
            Box::new(AssignSlabToFloorPlateRegion {
                region,
                plate: plate_with_section(Some(SectionId(9))),
            }),
        ),
    ];
    for (what, cmd) in cases {
        assert!(!stack.run(&mut model, cmd), "{what}: 適用されてしまった");
        assert!(
            model.eq_ignoring_dofmap(&before),
            "{what}: モデルが変更されている"
        );
    }

    assert!(stack.run(
        &mut model,
        Box::new(AssignSlabToFloorPlateRegion {
            region,
            plate: plate_with_section(None),
        }),
    ));
    assert!(!model.eq_ignoring_dofmap(&before));
    assert!(
        !stack.run(
            &mut model,
            Box::new(AssignSlabToFloorPlateRegion {
                region,
                plate: plate_with_section(None),
            }),
        ),
        "版ありへの二重割当は Noop"
    );
    assert!(stack.run(&mut model, Box::new(UnsetFloorPlateRegion { region }),));
    assert!(stack.run(&mut model, Box::new(SetFloorPlateRegionNoPlate { region }),));
    assert!(model.validate().is_ok(), "{:?}", model.validate());
}

/// テスト用: 名前だけを指定して材料を足す。
fn stack_add_material(model: &mut sepika_core::model::Model, name: &str) {
    let id = MaterialId(model.materials.len() as u32);
    model.materials.push(sepika_core::model::Material {
        strength_factor: None,
        concrete_class: Default::default(),
        id,
        name: name.to_string(),
        category: MaterialCategory::Steel,
        young: 205000.0,
        poisson: 0.3,
        density: 7.85e-9,
        shear: None,
        fc: None,
        fy: None,
    });
}

#[test]
fn test_set_material_field_roundtrip() {
    let mut model = Model::default();
    let mut stack = UndoStack::new();
    stack.run(
        &mut model,
        Box::new(AddMaterial {
            name: "Fc21".into(),
            category: MaterialCategory::Concrete,
            young: 21500.0,
            poisson: 0.2,
            density: 2.3e-9,
            fc: Some(21.0),
            fy: None,
            strength_factor: None,
            concrete_class: Default::default(),
        }),
    );
    stack.run(
        &mut model,
        Box::new(SetMaterialField {
            id: MaterialId(0),
            field: MaterialField::Fc,
            value: Some(24.0),
        }),
    );
    assert_eq!(model.materials[0].fc, Some(24.0));
    stack.undo(&mut model);
    assert_eq!(model.materials[0].fc, Some(21.0));
}

#[test]
fn standard_concrete_young_cannot_be_changed_but_direct_material_can() {
    let mut model = Model::default();
    let mut stack = UndoStack::new();
    stack.run(
        &mut model,
        Box::new(AddMaterial {
            name: "Fc24".into(),
            category: MaterialCategory::Concrete,
            young: 22000.0,
            poisson: 0.2,
            density: 2.3e-9,
            fc: Some(24.0),
            fy: None,
            strength_factor: None,
            concrete_class: sepika_core::units::ConcreteClass::Normal,
        }),
    );
    stack.run(
        &mut model,
        Box::new(SetMaterialField {
            id: MaterialId(0),
            field: MaterialField::Young,
            value: Some(24000.0),
        }),
    );
    assert_eq!(model.materials[0].young, 22000.0);

    stack.run(
        &mut model,
        Box::new(AddMaterial {
            name: "Raw Fc24".into(),
            category: MaterialCategory::Concrete,
            young: 22000.0,
            poisson: 0.2,
            density: 2.3e-9,
            fc: Some(24.0),
            fy: None,
            strength_factor: None,
            concrete_class: sepika_core::units::ConcreteClass::UserDefined,
        }),
    );
    stack.run(
        &mut model,
        Box::new(SetMaterialField {
            id: MaterialId(1),
            field: MaterialField::Young,
            value: Some(24000.0),
        }),
    );
    assert_eq!(model.materials[1].young, 24000.0);
}

#[test]
fn steel_and_rebar_young_remain_editable() {
    let mut model = Model::default();
    let mut stack = UndoStack::new();
    for (category, name) in [
        (MaterialCategory::Steel, "SS400"),
        (MaterialCategory::Rebar, "SD345"),
    ] {
        stack.run(
            &mut model,
            Box::new(AddMaterial {
                name: name.into(),
                category,
                young: 205000.0,
                poisson: 0.3,
                density: 7.85e-9,
                fc: None,
                fy: Some(400.0),
                strength_factor: None,
                concrete_class: Default::default(),
            }),
        );
    }
    for id in [0, 1] {
        stack.run(
            &mut model,
            Box::new(SetMaterialField {
                id: MaterialId(id),
                field: MaterialField::Young,
                value: Some(200000.0),
            }),
        );
    }
    assert_eq!(model.materials[0].young, 200000.0);
    assert_eq!(model.materials[1].young, 200000.0);
}

#[test]
fn test_set_material_strength_factor_roundtrip() {
    let mut model = Model::default();
    let mut stack = UndoStack::new();
    stack.run(
        &mut model,
        Box::new(AddMaterial {
            name: "SA440".into(),
            category: MaterialCategory::Steel,
            young: 205000.0,
            poisson: 0.3,
            density: 7.85e-9,
            fc: None,
            fy: Some(440.0),
            strength_factor: None,
            concrete_class: Default::default(),
        }),
    );
    assert_eq!(model.materials[0].strength_factor, None, "既定は自動判定");

    stack.run(
        &mut model,
        Box::new(SetMaterialField {
            id: MaterialId(0),
            field: MaterialField::StrengthFactor,
            value: Some(1.2),
        }),
    );
    assert_eq!(model.materials[0].strength_factor, Some(1.2));

    stack.undo(&mut model);
    assert_eq!(
        model.materials[0].strength_factor, None,
        "取り消しで自動判定に戻る"
    );

    stack.redo(&mut model);
    assert_eq!(model.materials[0].strength_factor, Some(1.2));
}

#[test]
fn test_add_delete_load_case_roundtrip() {
    use sepika_core::ids::LoadCaseId;
    let mut model = Model::default();
    let mut stack = UndoStack::new();
    stack.run(&mut model, Box::new(AddLoadCase { name: "DL".into() }));
    stack.run(&mut model, Box::new(AddLoadCase { name: "LL".into() }));
    assert_eq!(model.load_cases.len(), 2);
    assert_eq!(model.load_cases[0].id, LoadCaseId(0));
    assert_eq!(model.load_cases[1].id, LoadCaseId(1));

    let before = model.clone();
    stack.run(&mut model, Box::new(DeleteLoadCase { id: LoadCaseId(0) }));
    assert_eq!(model.load_cases.len(), 1);
    assert_eq!(model.load_cases[0].id, LoadCaseId(0));
    assert_eq!(model.load_cases[0].name, "LL");

    stack.undo(&mut model);
    assert!(model.eq_ignoring_dofmap(&before));
}

#[test]
fn test_delete_load_case_referenced_by_combo_is_noop() {
    use sepika_core::ids::LoadCaseId;
    use sepika_core::model::LoadCombination;
    let mut model = Model::default();
    let mut stack = UndoStack::new();
    stack.run(&mut model, Box::new(AddLoadCase { name: "DL".into() }));
    model.combinations.push(LoadCombination {
        name: "combo".into(),
        terms: vec![(LoadCaseId(0), 1.0)],
    });
    stack.run(&mut model, Box::new(DeleteLoadCase { id: LoadCaseId(0) }));
    assert_eq!(model.load_cases.len(), 1, "組合せ参照中のケースは削除不可");
}

#[test]
fn test_add_delete_combination_roundtrip() {
    use sepika_core::ids::LoadCaseId;
    use sepika_core::model::LoadCombination;
    let mut model = Model::default();
    model.combinations.push(LoadCombination {
        name: "既存".into(),
        terms: vec![(LoadCaseId(0), 1.0)],
    });
    let mut stack = UndoStack::new();

    let combo = LoadCombination {
        name: "1.0DL+1.0LL".into(),
        terms: vec![(LoadCaseId(0), 1.0), (LoadCaseId(1), 1.0)],
    };
    stack.run(
        &mut model,
        Box::new(AddCombination {
            combo: combo.clone(),
        }),
    );
    assert_eq!(model.combinations.len(), 2);
    assert_eq!(model.combinations[1], combo);

    stack.undo(&mut model);
    assert_eq!(model.combinations.len(), 1);

    stack.redo(&mut model);
    assert_eq!(model.combinations.len(), 2);
    assert_eq!(model.combinations[1], combo);
}

#[test]
fn test_delete_combination_roundtrip_restores_position() {
    use sepika_core::ids::LoadCaseId;
    use sepika_core::model::LoadCombination;
    let mut model = Model::default();
    for (name, coef) in [("A", 1.0), ("B", 2.0), ("C", 3.0)] {
        model.combinations.push(LoadCombination {
            name: name.into(),
            terms: vec![(LoadCaseId(0), coef)],
        });
    }
    let before = model.clone();
    let mut stack = UndoStack::new();

    stack.run(&mut model, Box::new(DeleteCombination { index: 1 }));
    assert_eq!(model.combinations.len(), 2);
    assert_eq!(model.combinations[0].name, "A");
    assert_eq!(model.combinations[1].name, "C");

    stack.undo(&mut model);
    assert!(model.eq_ignoring_dofmap(&before));
    assert_eq!(model.combinations[1].name, "B");

    stack.redo(&mut model);
    assert_eq!(model.combinations.len(), 2);
    assert_eq!(model.combinations[0].name, "A");
    assert_eq!(model.combinations[1].name, "C");
}

#[test]
fn test_delete_combination_out_of_range_is_noop() {
    let mut model = Model::default();
    let mut stack = UndoStack::new();
    stack.run(&mut model, Box::new(DeleteCombination { index: 0 }));
    assert!(model.combinations.is_empty());
    assert!(!stack.can_undo());
}

#[test]
fn test_assign_and_unset_slab_roundtrip() {
    use crate::{AssignSlabToFloorPlateRegion, UnsetFloorPlateRegion};

    let mut model = square_with_region();
    let region = model.floor_assignment_regions.regions[0].id;
    let mut stack = UndoStack::new();
    stack.run(
        &mut model,
        Box::new(AssignSlabToFloorPlateRegion {
            region,
            plate: plate_with_section(None),
        }),
    );
    assert_eq!(model.slabs.len(), 1);
    assert_eq!(model.slabs[0].id, SlabId(0));
    assert_eq!(
        model.floor_assignment_regions.regions[0].assignment,
        sepika_core::model::PlateAssignment::Plate(SlabId(0))
    );
    assert!(model.validate().is_ok());

    stack.run(&mut model, Box::new(UnsetFloorPlateRegion { region }));
    assert!(model.slabs.is_empty());
    assert!(model.floor_assignment_regions.regions[0]
        .assignment
        .is_unset());

    stack.undo(&mut model);
    assert_eq!(model.slabs.len(), 1);
    assert_eq!(model.slabs[0].id, SlabId(0));
    assert_eq!(
        model.floor_assignment_regions.regions[0].assignment,
        sepika_core::model::PlateAssignment::Plate(SlabId(0))
    );

    stack.redo(&mut model);
    assert!(model.slabs.is_empty());
    assert!(model.floor_assignment_regions.regions[0]
        .assignment
        .is_unset());
}

/// 「版なし」／未設定への変更の undo で、取り除いた床板の `FloorRegion.slab_ids`
/// の所属も復元する（直後の状態で床領域と割当領域が食い違わない）。
#[test]
fn test_unset_floor_region_restores_floor_region_membership() {
    use crate::{AssignSlabToFloorPlateRegion, UnsetFloorPlateRegion};

    let mut model = square_with_region();
    let region = model.floor_assignment_regions.regions[0].id;
    let mut stack = UndoStack::new();
    stack.run(
        &mut model,
        Box::new(AssignSlabToFloorPlateRegion {
            region,
            plate: plate_with_section(None),
        }),
    );
    let report = sepika_core::region_rebuild::rebuild_floor_regions(&mut model);
    assert!(!model.floor_regions.is_empty(), "{report:?}");
    let slab = model.slabs[0].id;
    assert!(
        model
            .floor_regions
            .iter()
            .any(|r| r.slab_ids.contains(&slab)),
        "床領域が床板を所属させる: {:?}",
        model.floor_regions
    );

    stack.run(&mut model, Box::new(UnsetFloorPlateRegion { region }));
    assert!(model.slabs.is_empty());
    assert!(model
        .floor_regions
        .iter()
        .all(|r| !r.slab_ids.contains(&slab)));

    stack.undo(&mut model);
    assert_eq!(model.slabs.len(), 1);
    assert_eq!(model.slabs[0].id, slab);
    assert!(
        model
            .floor_regions
            .iter()
            .any(|r| r.slab_ids.contains(&slab)),
        "undo で床領域の所属も戻る: {:?}",
        model.floor_regions
    );
}

#[test]
fn test_delete_slab_middle_renumbers_and_roundtrips() {
    use sepika_core::model::{AreaLoad, DistributionMethod};
    let mut model = seeded_model(3, 0);
    let mut stack = UndoStack::new();
    model.elements.push(ElementData {
        id: ElemId(0),
        kind: ElementKind::Beam,
        nodes: smallvec![NodeId(0), NodeId(1)],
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
    });
    for (i, kind) in ["A", "B", "C"].iter().enumerate() {
        model.slabs.push(Slab {
            id: SlabId(i as u32),
            shape: SlabShape::Enclosed,
            plate: SlabPlate {
                loads: vec![AreaLoad {
                    kind: kind.to_string(),
                    value: 1.0,
                }],
                method: DistributionMethod::TributaryArea,
                ..Default::default()
            },
            reference_story: None,
            vertical_eccentricity_mm: None,
            tip_loads: Vec::new(),
        });
    }
    assert_eq!(model.slabs.len(), 3);
    for i in 0..3u32 {
        model.floor_assignment_regions.regions.push(
            sepika_core::model::FloorPlateAssignmentRegion {
                id: sepika_core::ids::FloorPlateAssignmentRegionId(i),
                boundary: vec![
                    sepika_core::model::SupportBoundary {
                        support: sepika_core::model::SupportMemberId::Primary(
                            sepika_core::ids::ElemId(0),
                        ),
                        span: [0.0, 0.1 * (i + 1) as f64],
                    };
                    3
                ],
                assignment: sepika_core::model::PlateAssignment::Plate(SlabId(i)),
            },
        );
    }
    let before = model.clone();

    stack.run(&mut model, Box::new(DeleteSlab { id: SlabId(1) }));
    assert_eq!(model.slabs.len(), 2);
    assert_eq!(model.slabs[0].id, SlabId(0));
    assert_eq!(model.slabs[0].plate.loads[0].kind, "A");
    assert_eq!(model.slabs[1].id, SlabId(1));
    assert_eq!(model.slabs[1].plate.loads[0].kind, "C");
    assert!(model.validate().is_ok());

    stack.undo(&mut model);
    assert!(model.eq_ignoring_dofmap(&before));
    assert!(model.validate().is_ok());

    stack.redo(&mut model);
    assert_eq!(model.slabs.len(), 2);
    assert_eq!(model.slabs[1].plate.loads[0].kind, "C");
}

#[test]
fn test_delete_slab_out_of_range_is_noop() {
    let mut model = Model::default();
    let mut stack = UndoStack::new();
    stack.run(&mut model, Box::new(DeleteSlab { id: SlabId(0) }));
    assert!(model.slabs.is_empty());
    assert!(!stack.can_undo());
}

fn make_story(id: u32, weight: Option<f64>) -> sepika_core::model::Story {
    sepika_core::model::Story {
        wall_weights: Vec::new(),
        level_kind: Default::default(),
        structure: Default::default(),
        id: StoryId(id),
        name: format!("{}F", id + 1),
        elevation: Some(id as f64 * 3000.0),
        sl_offset_mm: Some(0.0),
        node_ids: vec![],
        seismic_weight: weight,
        weight_override: None,
        dynamic_mass: None,
        standard_floor_load: None,
        column_finish_area_weight: 0.0,
        fireproof: Default::default(),
    }
}

#[test]
fn test_set_story_weight_roundtrip() {
    let mut model = Model::default();
    model.stories.push(make_story(0, None));
    let mut stack = UndoStack::new();

    stack.run(
        &mut model,
        Box::new(SetStoryWeight {
            story: StoryId(0),
            weight: Some(1234.5),
        }),
    );
    assert_eq!(model.stories[0].weight_override, Some(1234.5));
    assert_eq!(model.stories[0].seismic_weight, Some(1234.5));

    stack.undo(&mut model);
    assert_eq!(model.stories[0].weight_override, None);
    assert_eq!(model.stories[0].seismic_weight, None);

    stack.redo(&mut model);
    assert_eq!(model.stories[0].weight_override, Some(1234.5));
    assert_eq!(model.stories[0].seismic_weight, Some(1234.5));
}

/// 手入力の解除（`weight: None`）では実効値の自動算定値は据え置き、
/// 手入力フラグのみ落ちる（次の準備計算で再算定される）。
#[test]
fn test_clear_story_weight_override_keeps_auto_value() {
    let mut model = Model::default();
    model.stories.push(make_story(0, Some(500.0)));
    let mut stack = UndoStack::new();

    stack.run(
        &mut model,
        Box::new(SetStoryWeight {
            story: StoryId(0),
            weight: Some(800.0),
        }),
    );
    stack.run(
        &mut model,
        Box::new(SetStoryWeight {
            story: StoryId(0),
            weight: None,
        }),
    );
    assert_eq!(model.stories[0].weight_override, None);
    assert_eq!(model.stories[0].seismic_weight, Some(800.0));

    stack.undo(&mut model);
    assert_eq!(model.stories[0].weight_override, Some(800.0));
}

#[test]
fn test_set_story_weight_invalid_id_is_noop() {
    let mut model = Model::default();
    model.stories.push(make_story(0, Some(999.0)));
    let mut stack = UndoStack::new();

    stack.run(
        &mut model,
        Box::new(SetStoryWeight {
            story: StoryId(99),
            weight: Some(1.0),
        }),
    );
    assert_eq!(model.stories[0].seismic_weight, Some(999.0));
    assert!(!stack.can_undo());
}

#[test]
fn test_apply_prepared_model_roundtrip_with_generated_masters_and_records() {
    use sepika_core::dof::Dof;
    use sepika_core::model::{Constraint, MassMethod};

    let mut model = Model::default();
    for i in 0..2u32 {
        model.nodes.push(Node {
            id: NodeId(i),
            coord: [i as f64 * 1000.0, 0.0, 3000.0],
            restraint: Dof6Mask::FREE,
            mass: None,
            story: None,
            support_spring: None,
        });
    }
    assert_eq!(model.mass_method, MassMethod::CorrectedLumped);
    let before = model.clone();
    let mut stack = UndoStack::new();

    let mut rep_restraint = Dof6Mask::FREE;
    rep_restraint.set_fixed(Dof::Uz);
    rep_restraint.set_fixed(Dof::Rx);
    rep_restraint.set_fixed(Dof::Ry);
    let rep_node = Node {
        id: NodeId(2),
        coord: [500.0, 0.0, 3000.0],
        restraint: rep_restraint,
        mass: None,
        story: Some(StoryId(0)),
        support_spring: None,
    };
    let constraint = Constraint::rigid_diaphragm(StoryId(0), NodeId(2), vec![NodeId(0), NodeId(1)]);
    let generation = sepika_core::model::SeismicWeightGeneration {
        input_key: vec![1],
        output_key: vec![2],
        calculated_weights: vec![(StoryId(0), 1000.0)],
        automatic_node_stories: Vec::new(),
        automatic_diaphragms: vec![constraint.clone()],
        automatic_master_restraints: vec![(NodeId(2), rep_restraint)],
    };
    let mut prepared = before.clone();
    prepared.nodes[0].story = Some(StoryId(0));
    prepared.nodes[1].story = Some(StoryId(0));
    prepared.nodes.push(rep_node);
    let mut story = make_story(0, Some(1000.0));
    story.elevation = Some(3000.0);
    story.node_ids = vec![NodeId(0), NodeId(1)];
    prepared.stories = vec![story];
    prepared.constraints = vec![constraint];
    prepared.generated_masters = vec![NodeId(2)];
    prepared.wall_weight_generation = Some(sepika_core::model::WallWeightGenerationMode::Geometry);
    prepared.damper_mass_generation = Some(Default::default());
    prepared.seismic_weight_generation = Some(generation);
    prepared.mass_method = MassMethod::LumpedOnly;
    let applied = prepared.clone();
    assert!(stack.run(&mut model, Box::new(ApplyPreparedModel { prepared })));
    assert!(model.eq_ignoring_dofmap(&applied));

    assert!(model.validate_reference_ids().is_ok());

    stack.undo(&mut model);
    assert!(model.eq_ignoring_dofmap(&before));
    assert!(model.validate_reference_ids().is_ok());

    stack.redo(&mut model);
    assert!(model.eq_ignoring_dofmap(&applied));
}

/// 階数が減って不活性化された剛床代表節点（`generated_masters` には残るが
/// `restraint=FIXED`/`story=None`）の `DeleteNode` → undo(`InsertNode`) で
/// `generated_masters` が（ID 繰り上げ込みで）正しく維持されること。
#[test]
fn test_delete_leftover_generated_master_roundtrip() {
    let mut model = Model::default();
    model.nodes.push(Node {
        id: NodeId(0),
        coord: [0.0, 0.0, 0.0],
        restraint: Dof6Mask::FIXED,
        mass: None,
        story: None,
        support_spring: None,
    });
    model.nodes.push(Node {
        id: NodeId(1),
        coord: [3000.0, 0.0, 3000.0],
        restraint: Dof6Mask::FIXED,
        mass: None,
        story: None,
        support_spring: None,
    });
    model.nodes.push(Node {
        id: NodeId(2),
        coord: [6000.0, 0.0, 3000.0],
        restraint: Dof6Mask::FREE,
        mass: None,
        story: None,
        support_spring: None,
    });
    model.generated_masters = vec![NodeId(1)];
    model.elements.push(ElementData {
        id: sepika_core::ids::ElemId(0),
        kind: ElementKind::Beam,
        nodes: smallvec![NodeId(0), NodeId(2)],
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
    });
    let before = model.clone();
    let mut stack = UndoStack::new();

    stack.run(&mut model, Box::new(DeleteNode { id: NodeId(1) }));
    assert_eq!(model.nodes.len(), 2);
    assert!(model.generated_masters.is_empty());
    assert_eq!(model.elements[0].nodes[1], NodeId(1));
    assert!(model.validate().is_ok());

    stack.undo(&mut model);
    assert!(model.eq_ignoring_dofmap(&before));
    assert_eq!(model.generated_masters, vec![NodeId(1)]);
    assert!(model.validate().is_ok());

    stack.redo(&mut model);
    assert_eq!(model.nodes.len(), 2);
    assert!(model.generated_masters.is_empty());
}

#[test]
fn test_set_load_case_kind_roundtrip() {
    use sepika_core::ids::LoadCaseId;
    use sepika_core::model::LoadCaseKind;
    let mut model = Model::default();
    let mut stack = UndoStack::new();
    stack.run(&mut model, Box::new(AddLoadCase { name: "DL".into() }));
    assert_eq!(model.load_cases[0].kind, LoadCaseKind::Other);

    stack.run(
        &mut model,
        Box::new(SetLoadCaseKind {
            id: LoadCaseId(0),
            kind: LoadCaseKind::Dead,
        }),
    );
    assert_eq!(model.load_cases[0].kind, LoadCaseKind::Dead);

    stack.undo(&mut model);
    assert_eq!(model.load_cases[0].kind, LoadCaseKind::Other);

    stack.redo(&mut model);
    assert_eq!(model.load_cases[0].kind, LoadCaseKind::Dead);
}

#[test]
fn test_set_load_case_kind_invalid_id_is_noop() {
    use sepika_core::ids::LoadCaseId;
    use sepika_core::model::LoadCaseKind;
    let mut model = Model::default();
    let mut stack = UndoStack::new();
    stack.run(
        &mut model,
        Box::new(SetLoadCaseKind {
            id: LoadCaseId(0),
            kind: LoadCaseKind::Dead,
        }),
    );
    assert!(model.load_cases.is_empty());
}

/// 1 つの節点に複数の節点荷重を定義でき、追加・変更・削除が添字で行える。
/// undo は追加した順序ごと元へ戻す。
#[test]
fn test_nodal_loads_are_indexed_and_allow_duplicates_per_node() {
    use sepika_core::model::{LoadCaseKind, NodalLoad};
    let mut model = seeded_model(4, 0);
    let mut stack = UndoStack::new();
    stack.run(&mut model, Box::new(AddLoadCase { name: "LC0".into() }));

    let mut first = NodalLoad::manual(NodeId(3), [100.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
    first.name = "機器荷重".into();
    let mut second = NodalLoad::manual(NodeId(3), [0.0, 0.0, -50.0, 0.0, 0.0, 0.0]);
    second.name = "吊り荷重".into();
    for load in [first.clone(), second.clone()] {
        stack.run(
            &mut model,
            Box::new(AddNodalLoad {
                lc: LoadCaseId(0),
                load,
            }),
        );
    }
    assert_eq!(
        model.load_cases[0].nodal,
        vec![first.clone(), second.clone()]
    );

    let mut edited = second.clone();
    edited.values[2] = -80.0;
    stack.run(
        &mut model,
        Box::new(SetNodalLoad {
            lc: LoadCaseId(0),
            index: 1,
            load: edited.clone(),
        }),
    );
    assert_eq!(model.load_cases[0].nodal, vec![first.clone(), edited]);

    stack.run(
        &mut model,
        Box::new(DeleteNodalLoad {
            lc: LoadCaseId(0),
            index: 0,
        }),
    );
    assert_eq!(model.load_cases[0].nodal.len(), 1);
    stack.undo(&mut model);
    assert_eq!(model.load_cases[0].nodal[0], first);

    assert_eq!(model.load_cases[0].kind, LoadCaseKind::Other);
}

/// 準備計算が生成した荷重は編集・削除できない（コマンドが Noop を返す）。
/// UI 側でメニューを出さないだけでなく、コマンド層でも守る。
#[test]
fn test_auto_loads_reject_edit_and_delete() {
    use sepika_core::model::NodalLoad;
    let mut model = seeded_model(2, 0);
    let mut stack = UndoStack::new();
    stack.run(&mut model, Box::new(AddLoadCase { name: "DL".into() }));
    let auto = NodalLoad::auto(NodeId(0), [0.0, 0.0, -10.0, 0.0, 0.0, 0.0]);
    model.load_cases[0].replace_auto_loads(vec![auto.clone()], Vec::new());

    assert!(!stack.run(
        &mut model,
        Box::new(SetNodalLoad {
            lc: LoadCaseId(0),
            index: 0,
            load: NodalLoad::manual(NodeId(0), [999.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
        }),
    ));
    assert_eq!(
        model.load_cases[0].nodal,
        vec![auto.clone()],
        "変更できない"
    );

    assert!(!stack.run(
        &mut model,
        Box::new(DeleteNodalLoad {
            lc: LoadCaseId(0),
            index: 0,
        }),
    ));
    assert_eq!(
        model.load_cases[0].nodal,
        vec![auto.clone()],
        "削除できない"
    );

    // 追加も拒む。ここで受け付けると、逆操作の削除が拒む側の規則と食い違い、
    // undo が無言で効かなくなる。
    let added = stack.run(
        &mut model,
        Box::new(AddNodalLoad {
            lc: LoadCaseId(0),
            load: NodalLoad::auto(NodeId(1), [0.0, 0.0, -1.0, 0.0, 0.0, 0.0]),
        }),
    );
    assert!(!added, "自動生成分は追加コマンドで積めない");
    assert_eq!(model.load_cases[0].nodal, vec![auto], "件数が増えない");
    assert!(model.validate().is_ok());

    model.load_cases[0].nodal[0] = NodalLoad::manual(NodeId(0), [0.0, 0.0, -10.0, 0.0, 0.0, 0.0]);
    assert!(stack.run(
        &mut model,
        Box::new(SetNodalLoad {
            lc: LoadCaseId(0),
            index: 0,
            load: NodalLoad::manual(NodeId(0), [999.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
        })
    ));
    assert!(stack.run(
        &mut model,
        Box::new(DeleteNodalLoad {
            lc: LoadCaseId(0),
            index: 0
        })
    ));
    assert!(stack.run(
        &mut model,
        Box::new(AddNodalLoad {
            lc: LoadCaseId(0),
            load: NodalLoad::manual(NodeId(1), [0.0, 0.0, -1.0, 0.0, 0.0, 0.0]),
        })
    ));
}

#[test]
fn test_sync_slab_loads_to_case_creates_new_case() {
    use sepika_core::ids::{ElemId, LoadCaseId};
    use sepika_core::model::{LoadCaseKind, MemberLoad, MemberLoadKind, NodalLoad};
    let mut model = seeded_model(2, 1);
    let mut stack = UndoStack::new();

    let member = vec![MemberLoad::auto(
        ElemId(0),
        [0.0, 0.0, -1.0],
        MemberLoadKind::Distributed {
            a: 0.0,
            b: 1000.0,
            w1: 1.0,
            w2: 1.0,
        },
    )];
    let nodal = vec![NodalLoad::auto(NodeId(0), [0.0, 0.0, -5.0, 0.0, 0.0, 0.0])];

    stack.run(
        &mut model,
        Box::new(SyncSlabLoadsToCase {
            name: "床荷重(自動)".into(),
            kind: LoadCaseKind::Dead,
            nodal: nodal.clone(),
            member: member.clone(),
        }),
    );
    assert_eq!(model.load_cases.len(), 1);
    assert_eq!(model.load_cases[0].id, LoadCaseId(0));
    assert_eq!(model.load_cases[0].name, "床荷重(自動)");
    assert_eq!(model.load_cases[0].kind, LoadCaseKind::Dead);
    assert_eq!(model.load_cases[0].member, member);
    assert_eq!(model.load_cases[0].nodal, nodal);

    stack.undo(&mut model);
    assert!(model.load_cases.is_empty());

    stack.redo(&mut model);
    assert_eq!(model.load_cases.len(), 1);
}

#[test]
fn test_sync_slab_loads_to_case_keeps_manual_and_replaces_auto() {
    use sepika_core::ids::ElemId;
    use sepika_core::model::{LoadCaseKind, MemberLoad, MemberLoadKind};
    let mut model = seeded_model(3, 2);
    let mut stack = UndoStack::new();

    stack.run(
        &mut model,
        Box::new(AddLoadCase {
            name: "床荷重(自動)".into(),
        }),
    );
    let manual = MemberLoad::manual(
        ElemId(0),
        [0.0, 0.0, -1.0],
        MemberLoadKind::Distributed {
            a: 0.0,
            b: 500.0,
            w1: 9.0,
            w2: 9.0,
        },
    );
    stack.run(
        &mut model,
        Box::new(AddMemberLoad {
            lc: LoadCaseId(0),
            load: manual.clone(),
        }),
    );
    let before = model.clone();
    assert_eq!(model.load_cases[0].member.len(), 1);

    let auto_member = vec![MemberLoad::auto(
        ElemId(1),
        [0.0, 0.0, -1.0],
        MemberLoadKind::Distributed {
            a: 0.0,
            b: 2000.0,
            w1: 3.0,
            w2: 3.0,
        },
    )];
    stack.run(
        &mut model,
        Box::new(SyncSlabLoadsToCase {
            name: "床荷重(自動)".into(),
            kind: LoadCaseKind::Dead,
            nodal: Vec::new(),
            member: auto_member.clone(),
        }),
    );
    assert_eq!(model.load_cases.len(), 1);
    assert_eq!(
        model.load_cases[0].member,
        vec![manual.clone(), auto_member[0].clone()]
    );
    assert_eq!(model.load_cases[0].kind, LoadCaseKind::Dead);

    stack.run(
        &mut model,
        Box::new(SyncSlabLoadsToCase {
            name: "床荷重(自動)".into(),
            kind: LoadCaseKind::Dead,
            nodal: Vec::new(),
            member: auto_member.clone(),
        }),
    );
    assert_eq!(model.load_cases[0].member.len(), 2);
    assert_eq!(model.load_cases[0].member[0], manual);

    stack.undo(&mut model);
    stack.undo(&mut model);
    assert!(model.eq_ignoring_dofmap(&before));
}

/// 手入力扱いの荷重を同期内容として渡しても、自動生成分として積まれる
/// （手入力のまま積むと次の同期で消えず、実行のたびに荷重が増え続ける）。
#[test]
fn test_sync_slab_loads_marks_content_as_auto() {
    use sepika_core::ids::ElemId;
    use sepika_core::model::{LoadCaseKind, MemberLoad, MemberLoadKind};
    let mut model = seeded_model(2, 1);
    let mut stack = UndoStack::new();

    let content = vec![MemberLoad::manual(
        ElemId(0),
        [0.0, 0.0, -1.0],
        MemberLoadKind::Distributed {
            a: 0.0,
            b: 1000.0,
            w1: 2.0,
            w2: 2.0,
        },
    )];
    for _ in 0..3 {
        stack.run(
            &mut model,
            Box::new(SyncSlabLoadsToCase {
                name: "床荷重(自動)".into(),
                kind: LoadCaseKind::Dead,
                nodal: Vec::new(),
                member: content.clone(),
            }),
        );
    }
    assert_eq!(
        model.load_cases[0].member.len(),
        1,
        "同期のたびに増えてはいけない"
    );
    assert!(model.load_cases[0].member[0].source.is_auto());
}

#[test]
fn test_set_load_cfg_roundtrip() {
    use sepika_core::model::LoadCfg;
    let mut model = Model::default();
    assert!(model.load_cfg.is_none());
    let mut stack = UndoStack::new();

    let cfg = LoadCfg {
        steel_weight_factor: 1.05,
        ..Default::default()
    };
    stack.run(
        &mut model,
        Box::new(SetLoadCfg {
            cfg: Some(cfg.clone()),
        }),
    );
    assert_eq!(model.load_cfg, Some(cfg));

    stack.undo(&mut model);
    assert!(model.load_cfg.is_none());

    stack.redo(&mut model);
    assert_eq!(model.load_cfg.as_ref().unwrap().steel_weight_factor, 1.05);
}

/// 壁版コマンドの下地。柱・梁が囲む構面の 4 節点と、板厚を持つ断面 1 つを備え、
/// 断面未割当の `Enclosed` 壁版を 1 枚だけ持つモデル。
fn model_with_enclosed_wall_plate() -> Model {
    use sepika_core::model::{Section, WallPlate, WallPlateShape};

    let mut model = Model::default();
    for (i, coord) in [
        [0.0, 0.0, 0.0],
        [4000.0, 0.0, 0.0],
        [4000.0, 0.0, 3000.0],
        [0.0, 0.0, 3000.0],
    ]
    .into_iter()
    .enumerate()
    {
        model.nodes.push(Node {
            id: NodeId(i as u32),
            coord,
            restraint: Dof6Mask::FREE,
            mass: None,
            story: None,
            support_spring: None,
        });
    }
    model.sections.push(Section {
        frame_use: Some(sepika_core::model::FrameSectionUse::Wall),
        id: SectionId(0),
        name: "壁 t150".into(),
        area: 150.0 * 3000.0,
        iy: 1.0,
        iz: 1.0,
        j: 1.0,
        depth: 3000.0,
        width: 150.0,
        as_y: 1.0,
        as_z: 1.0,
        floor: None,
        panel_thickness: None,
        thickness: Some(150.0),
        shape: None,
        material: None,
        rebar_material: None,
        shear_rebar_material: None,
        steel_material: None,
        property_basis: Default::default(),
    });
    model.add_enclosed_wall_plate_from_nodes(
        &[NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
        WallPlate {
            src_wall_detailing_confirmed: false,
            src_steel_plate: None,
            dl_support: None,
            self_weight_shares: Vec::new(),
            id: WallPlateId(0),
            shape: WallPlateShape::Enclosed,
            section: None,
            opening_area: 0.0,
            opening_weight: 0.0,
            openings: vec![],
            loads: vec![],
            slit: Default::default(),
        },
    );
    model
}

/// 壁版の属性編集（開口・耐震スリット）が往復すること。
#[test]
fn test_set_wall_plate_attrs_roundtrip() {
    use sepika_core::model::WallOpening;
    let mut model = model_with_enclosed_wall_plate();
    let mut stack = UndoStack::new();
    let id = model.wall_plates[0].id;

    stack.run(
        &mut model,
        Box::new(SetWallPlateAttrs {
            src_wall_detailing_confirmed: false,
            src_steel_plate: None,
            dl_support: Some(sepika_core::model::WallDlSupport::LowerBeam),
            self_weight_shares: Vec::new(),
            id,
            opening_area: 200.0,
            opening_weight: 80.0,
            openings: vec![WallOpening {
                width: 900.0,
                height: 1800.0,
                offset: None,
            }],
            loads: vec![sepika_core::model::AreaLoad {
                kind: "増打ち".into(),
                value: 1.0e-3,
            }],
            slit: sepika_core::model::WallSlit {
                column_face: [true, false],
                beam_face: [false, true],
            },
        }),
    );
    assert_eq!(model.wall_plates[0].opening_area, 200.0);
    assert_eq!(model.wall_plates[0].opening_weight, 80.0);
    assert_eq!(model.wall_plates[0].openings.len(), 1);
    assert_eq!(model.wall_plates[0].finish_intensity(), 1.0e-3);
    assert_eq!(model.wall_plates[0].slit.column_face, [true, false]);
    assert_eq!(model.wall_plates[0].slit.beam_face, [false, true]);

    assert_eq!(
        model.wall_plates[0].dl_support,
        Some(sepika_core::model::WallDlSupport::LowerBeam)
    );
    stack.undo(&mut model);
    assert_eq!(model.wall_plates[0].dl_support, None);
    assert_eq!(model.wall_plates[0].opening_area, 0.0);
    assert_eq!(model.wall_plates[0].opening_weight, 0.0);
    assert!(model.wall_plates[0].openings.is_empty());
    assert!(model.wall_plates[0].loads.is_empty());
    assert!(!model.wall_plates[0].slit.any());
}

/// 存在しない壁版への属性編集は Noop（undo 履歴に積まれない）。
#[test]
fn test_set_wall_plate_attrs_missing_id_is_noop() {
    let mut model = Model::default();
    let mut stack = UndoStack::new();
    stack.run(
        &mut model,
        Box::new(SetWallPlateAttrs {
            src_wall_detailing_confirmed: false,
            src_steel_plate: None,
            dl_support: None,
            self_weight_shares: Vec::new(),
            id: WallPlateId(0),
            opening_area: 1.0,
            opening_weight: 2.0,
            openings: vec![],
            loads: vec![],
            slit: sepika_core::model::WallSlit {
                column_face: [true, true],
                beam_face: [false, false],
            },
        }),
    );
    assert!(!stack.can_undo());
}

/// 壁版の断面割当が往復し、実在しない断面は Noop になること
/// （`SetSlabSection` と同じ参照検証の規約）。
#[test]
fn test_set_wall_plate_section_roundtrip_and_rejects_dangling() {
    let mut model = model_with_enclosed_wall_plate();
    let mut stack = UndoStack::new();
    let id = model.wall_plates[0].id;
    let sec = model.sections[0].id;

    stack.run(
        &mut model,
        Box::new(SetWallPlateSection {
            id,
            section: Some(sec),
        }),
    );
    assert_eq!(model.wall_plates[0].section, Some(sec));
    stack.undo(&mut model);
    assert_eq!(model.wall_plates[0].section, None);

    stack.run(
        &mut model,
        Box::new(SetWallPlateSection {
            id,
            section: Some(SectionId(999)),
        }),
    );
    assert_eq!(model.wall_plates[0].section, None);
    assert!(!stack.can_undo());
}

#[test]
fn wall_plate_rejects_steel_as_primary_material_and_keeps_embedded_steel() {
    let mut model = model_with_enclosed_wall_plate();
    let mut stack = UndoStack::new();
    assert!(stack.run(
        &mut model,
        Box::new(AddMaterial {
            name: "鋼材".into(),
            category: MaterialCategory::Steel,
            young: 205000.0,
            poisson: 0.3,
            density: 7.85e-9,
            fc: None,
            fy: Some(235.0),
            strength_factor: None,
            concrete_class: Default::default(),
        })
    ));
    let plate = model.wall_plates[0].id;
    let steel = MaterialId(0);
    let base = model.sections[0].id;
    let mut steel_section = model.sections[0].clone();
    steel_section.id = SectionId(1);
    steel_section.material = Some(steel);
    model.sections.push(steel_section);
    assert!(stack.run(
        &mut model,
        Box::new(SetWallPlateSection {
            id: plate,
            section: Some(base),
        })
    ));
    assert!(stack.run(
        &mut model,
        Box::new(SetSectionMaterial {
            section: base,
            role: SectionMaterialRole::Steel,
            material: Some(steel),
        })
    ));

    let before = model.clone();
    let revision = stack.revision();
    let edits: [Box<dyn EditCommand>; 2] = [
        Box::new(SetWallPlateSection {
            id: plate,
            section: Some(SectionId(1)),
        }),
        Box::new(SetSectionMaterial {
            section: base,
            role: SectionMaterialRole::Main,
            material: Some(steel),
        }),
    ];
    for edit in edits {
        assert!(!stack.run(&mut model, edit));
        let error = stack.last_error().unwrap();
        assert!(error.contains("鋼板壁版 ID 0") && error.contains("重量は荷重として入力"));
        assert!(model.eq_ignoring_dofmap(&before));
        assert_eq!(stack.revision(), revision);
    }
}

#[test]
fn test_set_story_level_kind_roundtrip() {
    use sepika_core::model::StoryLevelKind;
    let mut model = Model::default();
    model.stories.push(make_story(0, None));
    let mut stack = UndoStack::new();

    stack.run(
        &mut model,
        Box::new(SetStoryLevelKind {
            story: StoryId(0),
            level_kind: StoryLevelKind::Penthouse { k: 0.5 },
        }),
    );
    assert_eq!(
        model.stories[0].level_kind,
        StoryLevelKind::Penthouse { k: 0.5 }
    );

    stack.undo(&mut model);
    assert_eq!(model.stories[0].level_kind, StoryLevelKind::Normal);
}

#[test]
fn test_set_multi_opening_mode_roundtrip() {
    use sepika_core::model::MultiOpeningMode;
    let mut model = Model::default();
    assert_eq!(model.multi_opening_mode, MultiOpeningMode::Equivalent);
    let mut stack = UndoStack::new();

    stack.run(
        &mut model,
        Box::new(SetMultiOpeningMode {
            mode: MultiOpeningMode::Envelope,
        }),
    );
    assert_eq!(model.multi_opening_mode, MultiOpeningMode::Envelope);

    stack.run(
        &mut model,
        Box::new(SetMultiOpeningMode {
            mode: MultiOpeningMode::Auto,
        }),
    );
    assert_eq!(model.multi_opening_mode, MultiOpeningMode::Auto);

    stack.undo(&mut model);
    assert_eq!(model.multi_opening_mode, MultiOpeningMode::Envelope);
    stack.undo(&mut model);
    assert_eq!(model.multi_opening_mode, MultiOpeningMode::Equivalent);

    stack.redo(&mut model);
    assert_eq!(model.multi_opening_mode, MultiOpeningMode::Envelope);
    stack.redo(&mut model);
    assert_eq!(model.multi_opening_mode, MultiOpeningMode::Auto);
}

#[test]
fn test_set_member_hysteresis_roundtrip() {
    use sepika_core::model::HysteresisModel;
    let mut model = seeded_model(2, 0);
    model.elements.push(ElementData {
        id: ElemId(0),
        kind: ElementKind::Beam,
        nodes: smallvec![NodeId(0), NodeId(1)],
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
    let mut stack = UndoStack::new();
    stack.run(
        &mut model,
        Box::new(SetMemberHysteresis {
            elem: ElemId(0),
            rule: HysteresisModel::Takeda,
        }),
    );
    assert_eq!(
        model.member_hysteresis(ElemId(0)),
        Some(HysteresisModel::Takeda)
    );
    stack.undo(&mut model);
    assert_eq!(model.member_hysteresis(ElemId(0)), None);
    stack.redo(&mut model);
    assert_eq!(
        model.member_hysteresis(ElemId(0)),
        Some(HysteresisModel::Takeda)
    );

    let mut stack2 = UndoStack::new();
    stack2.run(
        &mut model,
        Box::new(SetMemberHysteresis {
            elem: ElemId(99),
            rule: HysteresisModel::Standard,
        }),
    );
    assert_eq!(model.member_hysteresis(ElemId(99)), None);
}

#[test]
fn test_set_member_hysteresis_th_roundtrip() {
    use sepika_core::model::HysteresisModel;
    let mut model = seeded_model(3, 2);
    let mut stack = UndoStack::new();

    stack.run(
        &mut model,
        Box::new(SetMemberHysteresis {
            elem: ElemId(0),
            rule: HysteresisModel::Takeda,
        }),
    );
    assert_eq!(model.member_hysteresis_th_raw(ElemId(0)), None);

    stack.run(
        &mut model,
        Box::new(SetMemberHysteresisTh {
            elem: ElemId(0),
            rule_th: Some(HysteresisModel::OriginOriented),
        }),
    );
    assert_eq!(
        model.member_hysteresis_th_raw(ElemId(0)),
        Some(HysteresisModel::OriginOriented)
    );
    assert_eq!(
        model.member_hysteresis(ElemId(0)),
        Some(HysteresisModel::Takeda)
    );

    stack.undo(&mut model);
    assert_eq!(model.member_hysteresis_th_raw(ElemId(0)), None);
    assert_eq!(
        model.member_hysteresis(ElemId(0)),
        Some(HysteresisModel::Takeda)
    );

    stack.redo(&mut model);
    assert_eq!(
        model.member_hysteresis_th_raw(ElemId(0)),
        Some(HysteresisModel::OriginOriented)
    );

    let mut stack2 = UndoStack::new();
    stack2.run(
        &mut model,
        Box::new(SetMemberHysteresisTh {
            elem: ElemId(99),
            rule_th: Some(HysteresisModel::OriginOriented),
        }),
    );
    assert_eq!(model.member_hysteresis_th_raw(ElemId(99)), None);
}

#[test]
fn test_add_damper_creates_element_and_attr_roundtrip() {
    use sepika_core::model::{DamperKind, DamperProps};
    let mut model = seeded_model(3, 2);
    let before = model.clone();
    let new_id = ElemId(model.elements.len() as u32);
    let props = DamperProps {
        kind: DamperKind::Maxwell,
        kd: 120_000.0,
        c0: 2_000.0,
        alpha: 0.5,
        ..Default::default()
    };
    let elem = ElementData {
        id: new_id,
        kind: ElementKind::Damper,
        nodes: smallvec![NodeId(0), NodeId(2)],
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
    };
    let mut stack = UndoStack::new();
    stack.run(&mut model, Box::new(AddDamper { elem, props }));
    assert_eq!(model.elements.len(), 3);
    assert_eq!(model.elements[2].kind, ElementKind::Damper);
    assert_eq!(model.damper_props(new_id), Some(props));

    stack.undo(&mut model);
    assert!(model.eq_ignoring_dofmap(&before));
    assert_eq!(model.damper_props(new_id), None);

    stack.redo(&mut model);
    assert_eq!(model.damper_props(new_id), Some(props));
}

#[test]
fn test_set_damper_props_roundtrip() {
    use sepika_core::model::DamperProps;
    let mut model = seeded_model(3, 2);
    let e = ElemId(1);
    let p1 = DamperProps {
        kd: 100.0,
        c0: 10.0,
        alpha: 1.0,
        ..Default::default()
    };
    let mut stack = UndoStack::new();
    stack.run(
        &mut model,
        Box::new(SetDamperProps {
            elem: e,
            props: Some(p1),
        }),
    );
    assert_eq!(model.damper_props(e), Some(p1));
    stack.run(
        &mut model,
        Box::new(SetDamperProps {
            elem: e,
            props: None,
        }),
    );
    assert_eq!(model.damper_props(e), None);
    stack.undo(&mut model);
    assert_eq!(model.damper_props(e), Some(p1));
    stack.undo(&mut model);
    assert_eq!(model.damper_props(e), None);

    let mut stack2 = UndoStack::new();
    stack2.run(
        &mut model,
        Box::new(SetDamperProps {
            elem: ElemId(99),
            props: Some(p1),
        }),
    );
    assert_eq!(model.damper_props(ElemId(99)), None);
}

#[test]
fn deleting_a_damper_removes_all_its_properties_and_undo_restores_their_order() {
    use sepika_core::model::{DamperAttr, DamperProps};

    let mut baseline = seeded_model(3, 2);
    for elem in &mut baseline.elements {
        elem.kind = ElementKind::Damper;
        elem.local_axis.ref_vector = [0.0, 0.0, 1.0];
    }
    let props = |c0| DamperProps {
        c0,
        alpha: 1.0,
        ..Default::default()
    };
    let remaining_attr = DamperAttr {
        elem: ElemId(0),
        props: props(3000.0),
    };
    let mut remaining_elem = baseline.elements[1].clone();
    remaining_elem.id = ElemId(0);
    for rows in [
        [(0, 1000.0), (0, 2000.0), (1, 3000.0)],
        [(0, 1000.0), (1, 3000.0), (0, 2000.0)],
    ] {
        let mut model = baseline.clone();
        model.damper_attrs = rows
            .into_iter()
            .map(|(id, c0)| DamperAttr {
                elem: ElemId(id),
                props: props(c0),
            })
            .collect();
        let original = model.clone();
        assert_eq!(model.damper_props(ElemId(0)), Some(props(1000.0)));
        assert_eq!(model.damper_props(ElemId(1)), Some(props(3000.0)));

        let mut stack = UndoStack::new();
        assert!(stack.run(&mut model, Box::new(DeleteMember { id: ElemId(0) })));
        assert_eq!(model.damper_props(ElemId(0)), Some(remaining_attr.props));
        assert_eq!(model.elements, [remaining_elem.clone()]);
        assert_eq!(model.damper_attrs, [remaining_attr]);

        stack.undo(&mut model);
        assert!(model.eq_ignoring_dofmap(&original));
        assert_eq!(model.damper_props(ElemId(0)), Some(props(1000.0)));
        assert_eq!(model.damper_props(ElemId(1)), Some(props(3000.0)));

        stack.redo(&mut model);
        assert_eq!(model.damper_props(ElemId(0)), Some(remaining_attr.props));
        assert_eq!(model.elements, [remaining_elem.clone()]);
        assert_eq!(model.damper_attrs, [remaining_attr]);
    }
}

#[test]
fn member_deletion_rejects_a_damper_attr_to_a_missing_member_before_renumbering() {
    let mut model = seeded_model(3, 2);
    model.set_damper_props(ElemId(2), Some(Default::default()));
    let before = model.clone();
    let mut stack = UndoStack::new();

    assert!(!stack.run(&mut model, Box::new(DeleteMember { id: ElemId(0) })));
    let error = stack.last_error().unwrap();
    assert!(error.contains("制振ダンパー属性 -> 部材 2"), "{error}");
    assert!(model.eq_ignoring_dofmap(&before));
    assert_eq!(stack.revision(), 0);
    assert!(!stack.can_undo());
    assert!(!stack.can_redo());
}

#[test]
fn member_addition_and_restoration_reject_a_damper_attr_to_a_missing_member() {
    let mut before = seeded_model(3, 2);
    let beam = before.elements.pop().unwrap();
    let damper = ElementData {
        kind: ElementKind::Damper,
        ..beam.clone()
    };
    before.set_damper_props(ElemId(1), Some(Default::default()));
    for edit in [
        Box::new(AddMember { elem: beam }) as Box<dyn EditCommand>,
        Box::new(AddDamper {
            elem: damper,
            props: Default::default(),
        }),
    ] {
        let mut model = before.clone();
        let mut stack = UndoStack::new();
        assert!(!stack.run(&mut model, edit));
        let error = stack.last_error().unwrap();
        assert!(error.contains("制振ダンパー属性 -> 部材 1"), "{error}");
        assert!(model.eq_ignoring_dofmap(&before));
        assert_eq!(stack.revision(), 0);
    }

    let mut model = seeded_model(3, 2);
    let mut stack = UndoStack::new();
    assert!(stack.run(&mut model, Box::new(DeleteMember { id: ElemId(0) })));
    model.set_damper_props(ElemId(u32::MAX), Some(Default::default()));
    let before_undo = model.clone();
    stack.undo(&mut model);
    let error = stack.last_error().unwrap();
    assert!(
        error.contains("制振ダンパー属性 -> 部材 4294967295"),
        "{error}"
    );
    assert!(model.eq_ignoring_dofmap(&before_undo));
    assert!(stack.can_undo());
}

#[test]
fn test_damper_def_add_update_remove_roundtrip() {
    use sepika_core::model::{DamperDef, DamperKind, DamperProps};
    let mut model = Model::default();
    let mut stack = UndoStack::new();

    let def1 = DamperDef {
        name: "オイルダンパー A".to_string(),
        props: DamperProps {
            kind: DamperKind::Maxwell,
            kd: 100_000.0,
            c0: 1_000.0,
            alpha: 1.0,
            ..Default::default()
        },
    };
    stack.run(&mut model, Box::new(AddDamperDef { def: def1.clone() }));
    assert_eq!(model.damper_defs.len(), 1);
    assert_eq!(model.damper_defs[0], def1);

    let def1_updated = DamperDef {
        name: "オイルダンパー A（改）".to_string(),
        props: DamperProps {
            kd: 120_000.0,
            ..def1.props
        },
    };
    stack.run(
        &mut model,
        Box::new(UpdateDamperDef {
            index: 0,
            def: def1_updated.clone(),
        }),
    );
    assert_eq!(model.damper_defs[0], def1_updated);

    stack.undo(&mut model);
    assert_eq!(model.damper_defs[0], def1);

    stack.redo(&mut model);
    assert_eq!(model.damper_defs[0], def1_updated);

    let before_remove = model.clone();
    stack.run(&mut model, Box::new(RemoveDamperDef { index: 0 }));
    assert!(model.damper_defs.is_empty());
    stack.undo(&mut model);
    assert!(model.eq_ignoring_dofmap(&before_remove));
    assert_eq!(model.damper_defs[0], def1_updated);

    let mut stack2 = UndoStack::new();
    stack2.run(
        &mut model,
        Box::new(UpdateDamperDef {
            index: 99,
            def: def1,
        }),
    );
    assert_eq!(model.damper_defs.len(), 1);
    stack2.run(&mut model, Box::new(RemoveDamperDef { index: 99 }));
    assert_eq!(model.damper_defs.len(), 1);
}

#[test]
fn test_damper_def_removal_does_not_affect_assigned_member() {
    use sepika_core::model::{DamperDef, DamperKind, DamperProps};
    let mut model = seeded_model(3, 2);
    let def = DamperDef {
        name: "テスト用".to_string(),
        props: DamperProps {
            kind: DamperKind::Maxwell,
            kd: 50_000.0,
            c0: 500.0,
            alpha: 1.0,
            ..Default::default()
        },
    };
    let mut stack = UndoStack::new();
    stack.run(&mut model, Box::new(AddDamperDef { def: def.clone() }));
    stack.run(
        &mut model,
        Box::new(SetDamperProps {
            elem: ElemId(0),
            props: Some(def.props),
        }),
    );
    assert_eq!(model.damper_props(ElemId(0)), Some(def.props));

    stack.run(&mut model, Box::new(RemoveDamperDef { index: 0 }));
    assert!(model.damper_defs.is_empty());
    assert_eq!(model.damper_props(ElemId(0)), Some(def.props));
}

#[test]
fn test_set_member_detail_attr_add_replace_and_remove_roundtrip() {
    use sepika_core::model::{Haunch, JointKind, MemberDetailAttr, MemberJoint};
    let mut model = seeded_model(2, 1);
    let mut stack = UndoStack::new();

    let attr1 = MemberDetailAttr {
        elem: ElemId(0),
        haunch_i: Some(Haunch {
            length: 700.0,
            depth_increase: 200.0,
            width_increase: 0.0,
            qd1_face: None,
        }),
        haunch_j: None,
        joints: vec![],
    };
    stack.run(
        &mut model,
        Box::new(SetMemberDetailAttr {
            attr: attr1.clone(),
        }),
    );
    assert_eq!(model.member_detail_attrs, vec![attr1.clone()]);

    stack.undo(&mut model);
    assert!(model.member_detail_attrs.is_empty());

    stack.redo(&mut model);
    assert_eq!(model.member_detail_attrs, vec![attr1.clone()]);

    let attr2 = MemberDetailAttr {
        elem: ElemId(0),
        haunch_i: None,
        haunch_j: Some(Haunch {
            length: 500.0,
            depth_increase: 150.0,
            width_increase: 0.0,
            qd1_face: None,
        }),
        joints: vec![MemberJoint {
            distance: 1000.0,
            kind: JointKind::Shop,
        }],
    };
    stack.run(
        &mut model,
        Box::new(SetMemberDetailAttr {
            attr: attr2.clone(),
        }),
    );
    assert_eq!(model.member_detail_attrs, vec![attr2.clone()]);

    stack.undo(&mut model);
    assert_eq!(model.member_detail_attrs, vec![attr1.clone()]);

    stack.run(
        &mut model,
        Box::new(RemoveMemberDetailAttr { elem: ElemId(0) }),
    );
    assert!(model.member_detail_attrs.is_empty());

    stack.undo(&mut model);
    assert_eq!(model.member_detail_attrs, vec![attr1]);
}

#[test]
fn test_remove_member_detail_attr_missing_is_noop() {
    let mut model = Model::default();
    let mut stack = UndoStack::new();
    stack.run(
        &mut model,
        Box::new(RemoveMemberDetailAttr { elem: ElemId(0) }),
    );
    assert!(model.member_detail_attrs.is_empty());
    assert!(!stack.can_undo());
}

#[test]
fn edits_reject_details_for_a_missing_member_without_changing_model_or_history() {
    use sepika_core::model::MemberDetailAttr;

    let mut model = seeded_model(4, 2);
    let attr = MemberDetailAttr::new(ElemId(1));
    let mut member = model.elements[1].clone();
    member.local_axis.ref_vector = [0.0, 0.0, 1.0];
    let mut damper = member.clone();
    damper.kind = ElementKind::Damper;
    let mut stack = UndoStack::new();
    assert!(stack.run(&mut model, Box::new(DeleteMember { id: attr.elem })));

    let before_assignment = model.clone();
    let revision = stack.revision();
    assert!(!stack.run(
        &mut model,
        Box::new(SetMemberDetailAttr { attr: attr.clone() })
    ));
    let diagnostic = "部材の付帯情報（継手・ハンチ） -> 部材 1";
    assert!(stack.last_error().unwrap().contains(diagnostic));
    assert!(model.eq_ignoring_dofmap(&before_assignment));
    assert_eq!(stack.revision(), revision);

    model.member_detail_attrs.push(attr);
    let before = model.clone();
    for command in [
        Box::new(AddMember { elem: member }) as Box<dyn EditCommand>,
        Box::new(AddDamper {
            elem: damper,
            props: Default::default(),
        }),
        Box::new(DeleteMember { id: ElemId(0) }),
    ] {
        assert!(!stack.run(&mut model, command));
        assert!(stack.last_error().unwrap().contains(diagnostic));
        assert!(model.eq_ignoring_dofmap(&before));
        assert_eq!(stack.revision(), revision);
    }
    stack.undo(&mut model);
    assert!(stack.last_error().unwrap().contains(diagnostic));
    assert!(model.eq_ignoring_dofmap(&before));
    assert_eq!(stack.revision(), revision);
    assert!(stack.can_undo());
    assert!(!stack.can_redo());
}

#[test]
fn test_set_steel_design_attr_add_replace_and_remove_roundtrip() {
    use sepika_core::model::SteelDesignAttr;
    let mut model = seeded_model(3, 2);
    let mut stack = UndoStack::new();

    let attr1 = SteelDesignAttr {
        elem: ElemId(0),
        joint_flange_loss: 10.0,
        joint_web_loss: 0.0,
        scallop_web_loss: 0.0,
        lb_direct: None,
        lateral_brace_count: None,
        column_lateral_buckling_end_supports: None,
        lk_y_direct: None,
        lk_z_direct: None,
        c_direct: None,
    };
    stack.run(
        &mut model,
        Box::new(SetSteelDesignAttr {
            attr: attr1.clone(),
        }),
    );
    assert_eq!(model.steel_design_attrs, vec![attr1.clone()]);

    stack.undo(&mut model);
    assert!(model.steel_design_attrs.is_empty());

    stack.redo(&mut model);
    assert_eq!(model.steel_design_attrs, vec![attr1.clone()]);

    let attr2 = SteelDesignAttr {
        elem: ElemId(0),
        joint_flange_loss: 0.0,
        joint_web_loss: 0.0,
        scallop_web_loss: 20.0,
        lb_direct: Some((1000.0, 2000.0, 3000.0)),
        lateral_brace_count: Some(3),
        column_lateral_buckling_end_supports: None,
        lk_y_direct: Some(3500.0),
        lk_z_direct: Some(1750.0),
        c_direct: Some(1.5),
    };
    stack.run(
        &mut model,
        Box::new(SetSteelDesignAttr {
            attr: attr2.clone(),
        }),
    );
    assert_eq!(model.steel_design_attrs, vec![attr2.clone()]);

    stack.undo(&mut model);
    assert_eq!(model.steel_design_attrs, vec![attr1.clone()]);

    stack.run(
        &mut model,
        Box::new(RemoveSteelDesignAttr { elem: ElemId(0) }),
    );
    assert!(model.steel_design_attrs.is_empty());

    stack.undo(&mut model);
    assert_eq!(model.steel_design_attrs, vec![attr1]);
}

#[test]
fn test_remove_steel_design_attr_missing_is_noop() {
    let mut model = Model::default();
    let mut stack = UndoStack::new();
    stack.run(
        &mut model,
        Box::new(RemoveSteelDesignAttr { elem: ElemId(0) }),
    );
    assert!(model.steel_design_attrs.is_empty());
    assert!(!stack.can_undo());
}

#[test]
fn member_and_damper_addition_reject_a_hysteresis_ref_to_the_next_number() {
    use sepika_core::model::{HysteresisModel, MemberHysteresisAttr, RcBeamReference};

    let mut before = seeded_model(3, 2);
    let mut beam = before.elements.pop().unwrap();
    beam.local_axis.ref_vector = [0.0, 0.0, 1.0];
    let mut damper = beam.clone();
    damper.kind = ElementKind::Damper;
    before.member_hysteresis_attrs.push(MemberHysteresisAttr {
        elem: beam.id,
        rule: HysteresisModel::Auto,
        rule_th: None,
        rc_beam_reference: Some(RcBeamReference::AntisymmetricHalfMemberWithoutAxialForce),
    });
    for edit in [
        Box::new(AddMember { elem: beam }) as Box<dyn EditCommand>,
        Box::new(AddDamper {
            elem: damper,
            props: Default::default(),
        }),
    ] {
        let mut model = before.clone();
        let mut stack = UndoStack::new();
        assert!(!stack.run(&mut model, edit));
        let error = stack.last_error().unwrap();
        assert!(error.contains("部材の履歴則指定 -> 部材 1"), "{error}");
        assert!(model.eq_ignoring_dofmap(&before));
        assert_eq!(stack.revision(), 0);
    }
}

#[test]
fn undo_of_member_deletion_rejects_an_invalid_hysteresis_ref_before_renumbering() {
    use sepika_core::model::HysteresisModel;

    let mut model = seeded_model(3, 2);
    let mut stack = UndoStack::new();
    assert!(stack.run(&mut model, Box::new(DeleteMember { id: ElemId(0) })));
    model.set_member_hysteresis(ElemId(u32::MAX), HysteresisModel::Takeda);
    let before_undo = model.clone();
    stack.undo(&mut model);
    let error = stack.last_error().unwrap();
    assert!(
        error.contains("部材の履歴則指定 -> 部材 4294967295"),
        "{error}"
    );
    assert!(model.eq_ignoring_dofmap(&before_undo));
    assert!(stack.can_undo());
}

#[test]
fn deleting_a_member_removes_all_hysteresis_rows_and_undo_restores_their_order() {
    use sepika_core::model::{HysteresisModel::*, MemberHysteresisAttr, RcBeamReference};

    let mut model = seeded_model(4, 3);
    let reference = Some(RcBeamReference::AntisymmetricHalfMemberWithoutAxialForce);
    model.member_hysteresis_attrs = [
        (1, Takeda, Some(Retrograde), reference),
        (2, MaxPointOriented, None, None),
        (1, Retrograde, Some(OriginOriented), None),
        (0, Standard, None, None),
    ]
    .map(
        |(id, rule, rule_th, rc_beam_reference)| MemberHysteresisAttr {
            elem: ElemId(id),
            rule,
            rule_th,
            rc_beam_reference,
        },
    )
    .to_vec();
    let before = model.clone();
    let mut stack = UndoStack::new();
    assert!(stack.run(&mut model, Box::new(DeleteMember { id: ElemId(1) })));
    assert_eq!(model.elements[1].nodes, before.elements[2].nodes);
    assert_eq!(model.member_hysteresis(ElemId(1)), Some(MaxPointOriented));
    assert_eq!(
        model.member_hysteresis_th(ElemId(1)),
        Some(MaxPointOriented)
    );
    assert_eq!(model.member_rc_beam_reference(ElemId(1)), None);
    assert_eq!(model.member_hysteresis_attrs.len(), 2);

    let mut new_beam = before.elements[1].clone();
    new_beam.id = ElemId(2);
    new_beam.nodes = smallvec![NodeId(0), NodeId(3)];
    assert!(stack.run(&mut model, Box::new(AddMember { elem: new_beam })));
    assert_eq!(model.member_hysteresis(ElemId(2)), None);
    assert_eq!(model.member_hysteresis_th(ElemId(2)), None);
    assert_eq!(model.member_rc_beam_reference(ElemId(2)), None);

    stack.undo(&mut model);
    stack.undo(&mut model);
    assert!(model.eq_ignoring_dofmap(&before));
    assert_eq!(model.member_hysteresis(ElemId(1)), Some(Takeda));
    assert_eq!(model.member_hysteresis_th(ElemId(1)), Some(Retrograde));
    assert_eq!(model.member_rc_beam_reference(ElemId(1)), reference);

    stack.redo(&mut model);
    assert_eq!(model.member_hysteresis(ElemId(1)), Some(MaxPointOriented));
    assert_eq!(model.member_hysteresis_attrs.len(), 2);
}

#[test]
fn test_delete_member_shifts_and_restores_side_table_attrs() {
    use sepika_core::model::{DamperProps, Haunch, HysteresisModel, MemberDetailAttr};
    let mut model = seeded_model(3, 2);
    model.set_member_hysteresis(ElemId(0), HysteresisModel::Takeda);
    let props = DamperProps {
        kd: 90_000.0,
        c0: 1_500.0,
        alpha: 0.4,
        ..Default::default()
    };
    model.set_damper_props(ElemId(1), Some(props));
    let attr = MemberDetailAttr {
        elem: ElemId(0),
        haunch_i: Some(Haunch {
            length: 700.0,
            depth_increase: 200.0,
            width_increase: 0.0,
            qd1_face: None,
        }),
        haunch_j: None,
        joints: vec![],
    };
    model.member_detail_attrs.push(attr.clone());
    let before = model.clone();

    let mut stack = UndoStack::new();
    stack.run(&mut model, Box::new(DeleteMember { id: ElemId(0) }));
    assert_eq!(model.elements.len(), 1);
    assert_eq!(model.member_hysteresis(ElemId(0)), None);
    assert!(model.member_detail(ElemId(0)).is_none());
    assert_eq!(model.damper_props(ElemId(0)), Some(props));
    assert!(model.validate().is_ok());

    stack.undo(&mut model);
    assert!(model.eq_ignoring_dofmap(&before));
    assert_eq!(
        model.member_hysteresis(ElemId(0)),
        Some(HysteresisModel::Takeda)
    );
    assert_eq!(model.damper_props(ElemId(1)), Some(props));
    assert_eq!(model.member_detail(ElemId(0)), Some(&attr));

    stack.redo(&mut model);
    assert_eq!(model.damper_props(ElemId(0)), Some(props));
    assert_eq!(model.member_hysteresis(ElemId(0)), None);
    assert!(model.member_detail(ElemId(0)).is_none());

    let mut elem = before.elements[0].clone();
    elem.id = ElemId(1);
    assert!(stack.run(&mut model, Box::new(AddMember { elem })));
    assert_eq!(model.damper_props(ElemId(0)), Some(props));
    assert_eq!(model.damper_props(ElemId(1)), None);
    assert_eq!(model.member_hysteresis(ElemId(1)), None);
    assert!(model.member_detail(ElemId(1)).is_none());
    model.validate_reference_ids().unwrap();
}

/// `CompositeCommand`: ペースト相当（既存セルの `SetNodeCoord` ×2 ＋行追加の
/// `AddNode` ＋追加行への `SetNodeCoord`）を 1 undo で丸ごと復元すること。
#[test]
fn test_composite_paste_roundtrip() {
    let mut model = seeded_model(2, 0);
    let before = model.clone();
    let mut stack = UndoStack::new();

    stack.run(
        &mut model,
        Box::new(CompositeCommand {
            label: "節点座標の貼り付け".to_string(),
            children: vec![
                Box::new(SetNodeCoord {
                    node: NodeId(0),
                    coord: [10.0, 20.0, 30.0],
                }),
                Box::new(SetNodeCoord {
                    node: NodeId(1),
                    coord: [40.0, 50.0, 60.0],
                }),
                Box::new(AddNode {
                    coord: [0.0, 0.0, 0.0],
                    restraint: Dof6Mask::FREE,
                }),
                Box::new(SetNodeCoord {
                    node: NodeId(2),
                    coord: [70.0, 80.0, 90.0],
                }),
            ],
        }),
    );
    assert_eq!(model.nodes.len(), 3);
    assert_eq!(model.nodes[0].coord, [10.0, 20.0, 30.0]);
    assert_eq!(model.nodes[1].coord, [40.0, 50.0, 60.0]);
    assert_eq!(model.nodes[2].coord, [70.0, 80.0, 90.0]);
    assert_eq!(stack.undo_label(), Some("節点座標の貼り付け"));

    stack.undo(&mut model);
    assert!(model.eq_ignoring_dofmap(&before));

    stack.redo(&mut model);
    assert_eq!(model.nodes.len(), 3);
    assert_eq!(model.nodes[2].coord, [70.0, 80.0, 90.0]);
}

/// `CompositeCommand`: 行削除相当（`DeleteNode` を行番号の降順に並べた複合）の
/// undo 1 回で、ID の繰り上げ・部材参照の付け替えごと復元すること（§4.6 の前提）。
#[test]
fn test_composite_delete_nodes_descending_roundtrip() {
    let mut model = seeded_model(5, 0);
    model.elements.push(ElementData {
        id: ElemId(0),
        kind: ElementKind::Beam,
        nodes: smallvec![NodeId(0), NodeId(4)],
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
    });
    let before = model.clone();
    let mut stack = UndoStack::new();

    // 節点 1・3 の行削除。降順に並べ、先行する削除で後続の ID がずれないようにする。
    stack.run(
        &mut model,
        Box::new(CompositeCommand {
            label: "選択した 2 行を削除".to_string(),
            children: vec![
                Box::new(DeleteNode { id: NodeId(3) }),
                Box::new(DeleteNode { id: NodeId(1) }),
            ],
        }),
    );
    assert_eq!(model.nodes.len(), 3);
    assert_eq!(model.nodes[1].coord, [2000.0, 0.0, 0.0]);
    assert_eq!(model.nodes[2].coord, [4000.0, 0.0, 0.0]);
    assert_eq!(model.elements[0].nodes[1], NodeId(2));
    assert!(model.validate().is_ok());

    stack.undo(&mut model);
    assert!(model.eq_ignoring_dofmap(&before));

    stack.redo(&mut model);
    assert_eq!(model.nodes.len(), 3);
    assert_eq!(model.elements[0].nodes[1], NodeId(2));
}

/// 壁領域の境界だけが参照する節点（部材からは参照されない）は削除できない
/// （敵対的レビューで発覚: `node_referenced_outside_elements` が `wall_regions` を
/// 見ていなかった。実運用では壁領域の境界節点は必ず柱・梁からも参照されるため
/// 顕在化しにくいが、防御的にここでも保護する）。
#[test]
fn test_delete_node_used_by_wall_region_boundary_is_noop() {
    use sepika_core::ids::WallRegionId;
    use sepika_core::model::WallRegion;

    let mut model = seeded_model(2, 0);
    model
        .wall_regions
        .push(WallRegion::new(WallRegionId(0), vec![NodeId(0), NodeId(1)]));
    let mut stack = UndoStack::new();
    stack.run(&mut model, Box::new(DeleteNode { id: NodeId(0) }));
    assert_eq!(model.nodes.len(), 2, "壁領域が参照する節点は削除できない");
}

/// 断面・材料削除の ID 繰り上げが二次部材の参照にも波及し、
/// 二次部材が参照中の断面・材料は削除ガードで Noop になること。
#[test]
fn test_delete_section_material_shift_and_guard_secondary_refs() {
    use sepika_core::model::Material;
    let mut model = Model::default();
    for i in 0..2u32 {
        model.nodes.push(Node {
            id: NodeId(i),
            coord: [f64::from(i) * 1000.0, 0.0, 0.0],
            restraint: Dof6Mask::FREE,
            mass: None,
            story: None,
            support_spring: None,
        });
        let mut section = bare_section(SectionId(i), Some(MaterialId(i)));
        section.frame_use = Some(sepika_core::model::FrameSectionUse::Girder);
        model.sections.push(section);
        model.materials.push(Material {
            id: MaterialId(i),
            name: format!("M{}", i),
            category: MaterialCategory::Steel,
            young: 205000.0,
            poisson: 0.3,
            density: 7.85e-9,
            shear: None,
            fc: None,
            fy: None,
            concrete_class: Default::default(),
            strength_factor: None,
        });
    }
    let mut sm = make_sm(0, sepika_core::model::SecondaryMemberKind::Beam);
    sm.name = "小梁".into();
    sm.section = Some(SectionId(1));
    model.sections[1].frame_use = Some(sepika_core::model::FrameSectionUse::Beam);
    model.unassigned_beams.push(sm);
    let mut stack = UndoStack::new();

    stack.run(&mut model, Box::new(DeleteSection { id: SectionId(0) }));
    stack.run(&mut model, Box::new(DeleteMaterial { id: MaterialId(0) }));
    assert_eq!(model.unassigned_beams[0].section, Some(SectionId(0)));
    assert_eq!(model.sections[0].material, Some(MaterialId(0)));
    assert!(model.validate().is_ok());

    stack.run(&mut model, Box::new(DeleteSection { id: SectionId(0) }));
    stack.run(&mut model, Box::new(DeleteMaterial { id: MaterialId(0) }));
    assert_eq!(
        model.sections.len(),
        1,
        "二次部材が参照する断面は削除できない"
    );
    assert_eq!(model.materials.len(), 1, "断面が参照する材料は削除できない");
}

/// 部材削除が一本部材指定（girder_groups）から当該部材を連動削除し、
/// 残る参照は ID 繰り上げに追従し、undo で完全復元されること。
/// 従来は girder_groups が繰り上げの対象外で、部材削除後にグループが
/// 無関係な部材のモーメントを検定に合成していた。
#[test]
fn test_delete_member_cascades_girder_groups_and_restores() {
    let mut model = seeded_model(3, 2);
    model.girder_groups = vec![vec![ElemId(0), ElemId(1)]];
    let before = model.clone();
    let mut stack = UndoStack::new();

    stack.run(&mut model, Box::new(DeleteMember { id: ElemId(0) }));
    assert_eq!(model.girder_groups, vec![vec![ElemId(0)]]);
    assert!(model.validate().is_ok());

    stack.undo(&mut model);
    assert!(model.eq_ignoring_dofmap(&before));
    assert!(model.validate().is_ok());
}

/// `Model::validate` が girder_groups のダングリング参照を検出すること。
#[test]
fn test_validate_detects_dangling_girder_group() {
    let mut model = seeded_model(3, 2);
    model.girder_groups = vec![vec![ElemId(5)]];
    assert!(model.validate().is_err());
}

/// 失敗したコマンドが redo 履歴を消さないこと。従来は失敗（Noop）でも
/// `undone.clear()` が走り、undo 直後に無効な操作をすると redo が失われていた。
#[test]
fn test_failed_command_keeps_redo_history() {
    let mut model = Model::default();
    let mut stack = UndoStack::new();
    stack.run(
        &mut model,
        Box::new(AddNode {
            coord: [1.0, 2.0, 3.0],
            restraint: Dof6Mask::FREE,
        }),
    );
    stack.undo(&mut model);
    assert!(stack.can_redo(), "undo 直後は redo できる");

    let applied = stack.run(
        &mut model,
        Box::new(SetNodeCoord {
            node: NodeId(99),
            coord: [0.0, 0.0, 0.0],
        }),
    );
    assert!(!applied, "失敗したコマンドは適用されない");
    assert!(stack.can_redo(), "失敗したコマンドで redo 履歴が消えない");
    stack.redo(&mut model);
    assert_eq!(model.nodes.len(), 1, "redo で節点追加が再適用される");
}

fn h_shape() -> sepika_core::section_shape::SectionShape {
    sepika_core::section_shape::SectionShape::SteelH {
        root_r: Some(0.0),
        height: 300.0,
        width: 150.0,
        web_thick: 6.5,
        flange_thick: 9.0,
    }
}

/// 符号＋階が同じ断面は追加できない。符号か階のどちらかが違えば追加できる。
/// GUI の事前検証を経ない呼び出しでも不変条件を守るため、コマンド側で拒否する。
#[test]
fn test_add_section_shape_rejects_duplicate_key() {
    let mut model = Model::default();
    let mut stack = UndoStack::new();
    let add = |name: &str, floor: Option<&str>, id: u32| AddSectionShape {
        shape: h_shape(),
        new_id: SectionId(id),
        name: name.into(),
        floor: floor.map(str::to_string),
        frame_use: Some(sepika_core::model::FrameSectionUse::Column),
    };

    stack.run(&mut model, Box::new(add("C1", Some("1"), 0)));
    assert_eq!(model.sections.len(), 1);

    stack.run(&mut model, Box::new(add("C1", Some("1"), 1)));
    assert_eq!(model.sections.len(), 1, "符号＋階の重複は追加できない");

    stack.run(&mut model, Box::new(add("C1", Some("2"), 1)));
    assert_eq!(model.sections.len(), 2);
    assert_eq!(model.sections[1].floor.as_deref(), Some("2"));

    stack.run(&mut model, Box::new(add("C1", None, 2)));
    assert_eq!(model.sections.len(), 3);
    stack.run(&mut model, Box::new(add("C1", None, 3)));
    assert_eq!(model.sections.len(), 3, "階なしどうしの符号重複も拒否する");
}

/// 符号・階の変更は他断面との衝突を拒否し、空いているキーへの変更を取り消せる。
#[test]
fn test_set_section_name_rejects_duplicate_key() {
    let mut model = Model::default();
    let mut stack = UndoStack::new();
    for (i, floor) in ["1", "2"].iter().enumerate() {
        stack.run(
            &mut model,
            Box::new(AddSectionShape {
                shape: h_shape(),
                new_id: SectionId(i as u32),
                name: "C1".into(),
                floor: Some((*floor).to_string()),
                frame_use: Some(sepika_core::model::FrameSectionUse::Column),
            }),
        );
    }

    stack.run(
        &mut model,
        Box::new(SetSectionName {
            id: SectionId(1),
            name: "C1".into(),
            floor: Some("1".into()),
        }),
    );
    assert_eq!(model.sections[1].floor.as_deref(), Some("2"), "衝突は拒否");

    stack.run(
        &mut model,
        Box::new(SetSectionName {
            id: SectionId(1),
            name: "C9".into(),
            floor: Some("3".into()),
        }),
    );
    assert_eq!(model.sections[1].name, "C9");
    assert_eq!(model.sections[1].floor.as_deref(), Some("3"));
    stack.undo(&mut model);
    assert_eq!(model.sections[1].name, "C1");
    assert_eq!(model.sections[1].floor.as_deref(), Some("2"));
}

/// 断面形状を変更しても符号と階は維持する（同一性キーが形状変更で消えない）。
#[test]
fn test_edit_section_shape_keeps_name_and_floor() {
    let mut model = Model::default();
    let mut stack = UndoStack::new();
    stack.run(
        &mut model,
        Box::new(AddSectionShape {
            shape: h_shape(),
            new_id: SectionId(0),
            name: "C1".into(),
            floor: Some("1".into()),
            frame_use: Some(sepika_core::model::FrameSectionUse::Column),
        }),
    );
    stack.run(
        &mut model,
        Box::new(EditSectionShape {
            section: SectionId(0),
            new_shape: sepika_core::section_shape::SectionShape::SteelBox {
                height: 300.0,
                width: 300.0,
                thick: 12.0,
                horizontal_thick: 12.0,
                corner_r: Some(0.0),
            },
            frame_use: Some(sepika_core::model::FrameSectionUse::Column),
        }),
    );
    assert_eq!(model.sections[0].name, "C1");
    assert_eq!(model.sections[0].floor.as_deref(), Some("1"));
    assert!(matches!(
        model.sections[0].shape,
        Some(sepika_core::section_shape::SectionShape::SteelBox { .. })
    ));
}

/// カタログ断面の追加も符号の重複を拒否する（同じカタログ断面を 2 回追加できない）。
#[test]
fn test_add_catalog_section_rejects_duplicate_key() {
    let mut model = Model::default();
    let mut stack = UndoStack::new();
    let mut sec = h_shape().to_section(SectionId(0), "H-300x150x6.5x9".into());
    sec.frame_use = Some(sepika_core::model::FrameSectionUse::Girder);

    stack.run(
        &mut model,
        Box::new(AddCatalogSection {
            section: sec.clone(),
        }),
    );
    assert_eq!(model.sections.len(), 1);
    stack.run(&mut model, Box::new(AddCatalogSection { section: sec }));
    assert_eq!(model.sections.len(), 1, "同じ符号は 2 回追加できない");

    stack.undo(&mut model);
    assert_eq!(model.sections.len(), 0);
}

/// 階 `levels` と、標高 `zs` の節点を持つモデル。
fn story_edit_model(zs: &[f64], levels: &[(&str, f64)]) -> Model {
    use sepika_core::dof::Dof6Mask;
    use sepika_core::model::Node;

    Model {
        nodes: zs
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
            .collect(),
        stories: levels
            .iter()
            .enumerate()
            .map(|(i, &(name, elevation))| {
                let mut story = make_story(i as u32, None);
                story.name = name.into();
                story.elevation = Some(elevation);
                story
            })
            .collect(),
        ..Default::default()
    }
}

/// 階の追加は標高昇順の位置へ入り、以降の階の ID が繰り上がる。undo で元に戻る。
#[test]
fn 階共通柱仕上げの編集と階操作は設定を保持してundoできる() {
    let mut model = story_edit_model(
        &[0.0, 3000.0, 6000.0],
        &[("1F", 0.0), ("2F", 3000.0), ("RF", 6000.0)],
    );
    let original = model.clone();
    let mut undo = UndoStack::new();
    assert!(undo.run(
        &mut model,
        Box::new(SetColumnFinishAreaWeight {
            story: StoryId(1),
            weight_n_per_mm2: 0.002
        })
    ));
    assert_eq!(model.stories[1].column_finish_area_weight, 0.002);
    for q in [-0.001, f64::NAN, f64::INFINITY] {
        assert!(!undo.run(
            &mut model,
            Box::new(SetColumnFinishAreaWeight {
                story: StoryId(1),
                weight_n_per_mm2: q
            })
        ));
    }
    let configured = model.clone();
    undo.run(
        &mut model,
        Box::new(AddStory {
            name: "中間階".into(),
            elevation: Some(1500.0),
            sl_offset_mm: Some(0.0),
        }),
    );
    assert_eq!(model.stories[1].column_finish_area_weight, 0.0);
    assert_eq!(model.stories[2].column_finish_area_weight, 0.002);
    undo.undo(&mut model);
    assert!(model.eq_ignoring_dofmap(&configured));
    undo.run(
        &mut model,
        Box::new(SetStoryLevel {
            story: StoryId(1),
            name: "2F".into(),
            elevation: Some(3500.0),
            sl_offset_mm: Some(0.0),
        }),
    );
    assert_eq!(model.stories[1].column_finish_area_weight, 0.002);
    undo.undo(&mut model);
    assert!(model.eq_ignoring_dofmap(&configured));
    undo.run(&mut model, Box::new(DeleteStory { story: StoryId(1) }));
    assert!(model
        .stories
        .iter()
        .all(|s| s.column_finish_area_weight == 0.0));
    undo.undo(&mut model);
    assert!(model.eq_ignoring_dofmap(&configured));
    undo.undo(&mut model);
    assert!(model.eq_ignoring_dofmap(&original));
    undo.redo(&mut model);
    assert!(model.eq_ignoring_dofmap(&configured));
}

#[test]
fn story_fireproof_edit_undo_and_story_insertion() {
    use sepika_core::model::{FireproofKind, StoryFireproof};
    let mut model = story_edit_model(&[0.0, 3000.0], &[("1F", 0.0), ("2F", 3000.0)]);
    let initial = model.clone();
    let conditions = StoryFireproof {
        steel_kind: FireproofKind::Spray,
        steel_column_area_weight: 0.001,
        steel_beam_area_weight: 0.002,
        cft_kind: FireproofKind::Board,
        cft_column_area_weight: 0.003,
    };
    let mut undo = UndoStack::new();
    assert!(undo.run(
        &mut model,
        Box::new(SetStoryFireproof {
            story: StoryId(1),
            conditions
        })
    ));
    assert_eq!(model.stories[1].fireproof, conditions);
    for q in [-1.0, f64::NAN, f64::INFINITY] {
        assert!(!undo.run(
            &mut model,
            Box::new(SetStoryFireproof {
                story: StoryId(1),
                conditions: StoryFireproof {
                    steel_beam_area_weight: q,
                    ..conditions
                }
            })
        ));
    }
    undo.run(
        &mut model,
        Box::new(AddStory {
            name: "中間階".into(),
            elevation: Some(1500.0),
            sl_offset_mm: Some(0.0),
        }),
    );
    assert_eq!(model.stories[1].fireproof, StoryFireproof::default());
    assert_eq!(model.stories[2].fireproof, conditions);
    undo.undo(&mut model);
    undo.undo(&mut model);
    assert!(model.eq_ignoring_dofmap(&initial));
    undo.redo(&mut model);
    assert_eq!(model.stories[1].fireproof, conditions);
}

#[test]
fn test_add_story_inserts_in_elevation_order_and_renumbers() {
    let mut model = story_edit_model(&[0.0, 4000.0, 11000.0], &[("1F", 4000.0), ("3F", 11000.0)]);
    model.nodes[2].story = Some(StoryId(1));
    model
        .constraints
        .push(sepika_core::model::Constraint::rigid_diaphragm(
            StoryId(1),
            NodeId(2),
            vec![],
        ));
    let mut undo = UndoStack::new();

    undo.run(
        &mut model,
        Box::new(AddStory {
            name: "2F".into(),
            elevation: Some(7500.0),
            sl_offset_mm: Some(0.0),
        }),
    );

    let names: Vec<&str> = model.stories.iter().map(|s| s.name.as_str()).collect();
    assert_eq!(names, vec!["1F", "2F", "3F"], "標高昇順に挿入される");
    assert!(
        model
            .stories
            .iter()
            .enumerate()
            .all(|(i, s)| s.id.index() == i),
        "StoryId ＝配列位置の不変条件が保たれる"
    );
    assert_eq!(
        model.nodes[2].story,
        Some(StoryId(2)),
        "3F の参照が繰り上がる"
    );
    assert_eq!(
        model.diaphragms_of(StoryId(2)).count(),
        1,
        "剛床の参照も繰り上がる"
    );
    assert!(model.validate().is_ok());

    undo.undo(&mut model);
    assert_eq!(model.stories.len(), 2);
    assert_eq!(model.nodes[2].story, Some(StoryId(1)));
    assert_eq!(model.diaphragms_of(StoryId(1)).count(), 1);
}

/// 階の削除は階定義だけを消し、節点・部材は残す。削除した階の剛床は取り除かれ、
/// その階に属していた節点は所属階を失う。上位階の ID は繰り下がる。
#[test]
fn test_delete_story_keeps_nodes_and_drops_its_diaphragm() {
    let mut model = story_edit_model(
        &[0.0, 4000.0, 7500.0, 11000.0],
        &[("1F", 4000.0), ("2F", 7500.0), ("3F", 11000.0)],
    );
    model.nodes[1].story = Some(StoryId(0));
    model.nodes[2].story = Some(StoryId(1));
    model.nodes[3].story = Some(StoryId(2));
    for (sid, nid) in [(0u32, 1u32), (1, 2), (2, 3)] {
        model
            .constraints
            .push(sepika_core::model::Constraint::rigid_diaphragm(
                StoryId(sid),
                NodeId(nid),
                vec![],
            ));
    }
    let n_nodes = model.nodes.len();
    let mut undo = UndoStack::new();

    undo.run(&mut model, Box::new(DeleteStory { story: StoryId(1) }));

    assert_eq!(model.nodes.len(), n_nodes, "節点は消えない");
    let names: Vec<&str> = model.stories.iter().map(|s| s.name.as_str()).collect();
    assert_eq!(names, vec!["1F", "3F"]);
    assert_eq!(model.nodes[2].story, None, "削除した階の節点は所属階を失う");
    assert_eq!(
        model.nodes[3].story,
        Some(StoryId(1)),
        "上位階の参照が繰り下がる"
    );
    assert_eq!(model.constraints.len(), 2, "削除した階の剛床だけが消える");
    assert_eq!(model.diaphragms_of(StoryId(1)).count(), 1);
    assert!(model.validate().is_ok());

    undo.undo(&mut model);
    assert_eq!(model.stories.len(), 3);
    assert_eq!(model.nodes[2].story, Some(StoryId(1)));
    assert_eq!(model.constraints.len(), 3);
}

#[test]
fn reversed_fl_edit_is_rejected_without_changing_floor_ids_or_references() {
    let mut model = story_edit_model(
        &[0.0, 4000.0, 7500.0],
        &[("1F", 0.0), ("2F", 4000.0), ("3F", 7500.0)],
    );
    model.nodes[1].story = Some(StoryId(1));
    model.nodes[2].story = Some(StoryId(2));
    let original = model.clone();
    let mut undo = UndoStack::new();
    assert!(!undo.run(
        &mut model,
        Box::new(SetStoryLevel {
            story: StoryId(1),
            name: "RF".into(),
            elevation: Some(9000.0),
            sl_offset_mm: Some(0.0)
        })
    ));
    assert!(undo.last_error().unwrap().contains("FL"));
    assert!(model.eq_ignoring_dofmap(&original));
    assert!(!undo.can_undo());
}

#[test]
fn lowest_fl_is_editable_without_moving_structure_nodes() {
    let mut model = story_edit_model(
        &[0.0, 4000.0, 7500.0],
        &[("1F", 0.0), ("2F", 4000.0), ("3F", 7500.0)],
    );
    let coordinates: Vec<_> = model.nodes.iter().map(|n| n.coord).collect();
    let mut undo = UndoStack::new();
    assert!(undo.run(
        &mut model,
        Box::new(SetStoryLevel {
            story: StoryId(0),
            name: "最下階".into(),
            elevation: Some(2000.0),
            sl_offset_mm: Some(-500.0)
        })
    ));
    assert_eq!(model.stories[0].fl_mm(), Some(2000.0));
    assert_eq!(model.stories[0].sl_mm(), Some(1500.0));
    assert_eq!(model.layers()[0].height, 2000.0);
    assert_eq!(
        model.nodes.iter().map(|n| n.coord).collect::<Vec<_>>(),
        coordinates
    );
    assert!(!undo.run(&mut model, Box::new(DeleteStory { story: StoryId(0) })));
    undo.undo(&mut model);
    assert_eq!(model.stories[0].fl_mm(), Some(0.0));
    undo.redo(&mut model);
    assert_eq!(model.stories[0].fl_mm(), Some(2000.0));
}

#[test]
fn nonfinite_or_reversed_sl_edits_are_atomic_and_missing_levels_can_be_repaired() {
    let mut model = story_edit_model(
        &[0.0, 3000.0, 6000.0],
        &[("1F", 500.0), ("2F", 3500.0), ("3F", 7000.0)],
    );
    let mut undo = UndoStack::new();
    for (fl, offset) in [
        (Some(f64::NAN), Some(0.0)),
        (Some(f64::INFINITY), Some(0.0)),
        (Some(3500.0), Some(f64::NAN)),
        (Some(3500.0), Some(f64::INFINITY)),
        (Some(3500.0), Some(5000.0)),
        (Some(f64::MAX), Some(f64::MAX)),
    ] {
        let original = model.clone();
        assert!(!undo.run(
            &mut model,
            Box::new(SetStoryLevel {
                story: StoryId(1),
                name: "2F".into(),
                elevation: fl,
                sl_offset_mm: offset
            })
        ));
        assert!(model.eq_ignoring_dofmap(&original));
    }
    model.stories[0].elevation = None;
    model.stories[2].sl_offset_mm = None;
    assert!(undo.run(
        &mut model,
        Box::new(SetStoryLevel {
            story: StoryId(0),
            name: "1F".into(),
            elevation: Some(500.0),
            sl_offset_mm: Some(-500.0)
        })
    ));
    assert_eq!(model.stories[0].sl_mm(), Some(0.0));
    assert!(model.stories[2].sl_mm().is_none());
}

/// 適用待ちコマンドがモデルの変更（階の削除など）の後に残っても、index が
/// 範囲外なら Noop になり、誤った階へ適用されない。
/// 注意: `StoryId ＝配列位置`が不変条件のため、範囲内の古い index は常に
/// 「その位置に居る階」へ適用されてしまう。範囲外 Noop と UI 側の適用順序
/// （削除は最後、1 フレーム 1 コマンド）が実際の防御線である。
#[test]
fn test_stale_story_commands_are_noop() {
    let mut model = story_edit_model(
        &[0.0, 4000.0, 7500.0],
        &[("1F", 0.0), ("2F", 4000.0), ("3F", 7500.0)],
    );
    let mut undo = UndoStack::new();

    assert_eq!(model.stories[2].id, StoryId(2));
    let stale_level = Box::new(SetStoryLevel {
        story: StoryId(2),
        name: "RF".into(),
        elevation: Some(9000.0),
        sl_offset_mm: Some(0.0),
    });
    let stale_delete = Box::new(DeleteStory { story: StoryId(2) });

    undo.run(&mut model, Box::new(DeleteStory { story: StoryId(1) }));
    assert_eq!(model.stories.len(), 2, "2F を削除すると残り 2 階");
    assert!(undo.can_undo());

    assert!(
        !undo.run(&mut model, stale_level),
        "範囲外の SetStoryLevel は Noop"
    );
    let names: Vec<&str> = model.stories.iter().map(|s| s.name.as_str()).collect();
    assert_eq!(names, vec!["1F", "3F"], "Noop はモデルを変えない");
    assert!(
        !undo.run(&mut model, stale_delete),
        "範囲外の DeleteStory は Noop（誤った階を消さない）"
    );
    assert_eq!(model.stories.len(), 2, "Noop はモデルを変えない");
    assert!(model.validate().is_ok());
}

/// 階への複製で使う、準備計算相当の所属階の割り当て（標高で階へ結び付ける）。
fn assign_node_stories(model: &mut Model) {
    let stories: Vec<(sepika_core::ids::StoryId, f64)> = model
        .stories
        .iter()
        .map(|s| (s.id, s.sl_mm().unwrap()))
        .collect();
    for n in &mut model.nodes {
        n.story = stories
            .iter()
            .find(|(_, z)| (n.coord[2] - z).abs() <= 1.0)
            .map(|(id, _)| *id);
    }
    for s in &mut model.stories {
        let ids: Vec<NodeId> = model
            .nodes
            .iter()
            .filter(|n| n.story == Some(s.id))
            .map(|n| n.id)
            .collect();
        s.node_ids = ids;
    }
}

/// 階への複製: 断面を複製先の階名で作り直して割り当て、undo で丸ごと戻す。
///
/// 階に属するかどうかは `Model::member_story`（材端節点のうちもっとも高い節点の
/// 所属階）で判定するため、階 `2F` には 1FL→2FL の柱と 2FL の大梁が属する。
#[test]
fn test_copy_story_assigns_sections_with_target_floor_name() {
    use crate::{CopyStory, CopyTargets};
    use sepika_core::frame_gen::{frame_model, FrameSpec};
    use sepika_core::ids::StoryId;

    let mut model = frame_model(&FrameSpec::default()).unwrap();
    assign_node_stories(&mut model);
    let sec_id = SectionId(model.sections.len() as u32);
    let mut c1 = bare_section(sec_id, None);
    c1.name = "C1".into();
    c1.frame_use = Some(sepika_core::model::FrameSectionUse::Girder);
    c1.floor = Some("2F".into());
    model.sections.push(c1);
    let targets_2f: Vec<sepika_core::ids::ElemId> = model
        .elements
        .iter()
        .filter(|e| model.member_story(e) == Some(StoryId(1)))
        .map(|e| e.id)
        .collect();
    assert!(!targets_2f.is_empty());
    for id in &targets_2f {
        model.elements[id.index()].section = Some(sec_id);
    }
    assert!(model.validate().is_ok(), "{:?}", model.validate());

    let n_sections = model.sections.len();
    let cmd = CopyStory {
        from: StoryId(1),
        to: vec![StoryId(2)],
        targets: CopyTargets {
            sections: true,
            ..Default::default()
        },
        overwrite: true,
    };
    let report = cmd.preview(&model);
    assert_eq!(report.sections_created, 1, "3F 用に C1 を 1 枚だけ複製する");
    assert_eq!(report.created_sections, vec!["C1 (3F)".to_string()]);

    let mut stack = UndoStack::new();
    assert!(stack.run(&mut model, Box::new(cmd)));
    let inserted = IdChange::SectionInserted(SectionId(n_sections as u32));
    assert_eq!(stack.id_changes(), &[inserted]);
    let copied = model
        .sections
        .iter()
        .find(|s| s.key() == ("C1", Some("3F")))
        .expect("C1 (3F) ができる");
    let assigned: Vec<&sepika_core::model::ElementData> = model
        .elements
        .iter()
        .filter(|e| model.member_story(e) == Some(StoryId(2)))
        .collect();
    assert!(!assigned.is_empty());
    assert!(assigned.iter().all(|e| e.section == Some(copied.id)));
    assert!(model.validate().is_ok(), "{:?}", model.validate());

    stack.undo(&mut model);
    assert_eq!(
        stack.id_changes(),
        &[IdChange::SectionRemoved(SectionId(n_sections as u32))]
    );
    assert_eq!(model.sections.len(), n_sections, "複製した断面が消える");
    assert!(model
        .elements
        .iter()
        .filter(|e| model.member_story(e) == Some(StoryId(2)))
        .all(|e| e.section.is_none()));
    stack.redo(&mut model);
    assert_eq!(stack.id_changes(), &[inserted]);
    assert_eq!(model.sections.len(), n_sections + 1);
}

/// 階への複製を 2 回実行しても、荷重が二重にならない（足すのではなく載せ替える）。
///
/// 足すだけにすると同じ部材へ同じ荷重が積み上がり、見た目では気づけないまま
/// 重い設計になる。複製先の手入力荷重を取り除いてから載せるため、2 回目は
/// 件数が変わらず `loads_replaced` に計上される。
#[test]
fn test_copy_story_replaces_loads_instead_of_stacking() {
    use crate::{CopyStory, CopyTargets};
    use sepika_core::frame_gen::{frame_model, FrameSpec};
    use sepika_core::ids::StoryId;
    use sepika_core::model::{MemberLoad, MemberLoadKind};

    let mut model = frame_model(&FrameSpec::default()).unwrap();
    assign_node_stories(&mut model);
    let girder = model
        .elements
        .iter()
        .find(|e| {
            model.member_story(e) == Some(StoryId(1))
                && model.nodes[e.nodes[0].index()].coord[2]
                    == model.nodes[e.nodes[1].index()].coord[2]
        })
        .map(|e| e.id)
        .expect("2F に大梁がある");
    model.load_cases[0].member.push(MemberLoad::manual(
        girder,
        [0.0, 0.0, -1.0],
        MemberLoadKind::Distributed {
            a: 0.0,
            b: 6000.0,
            w1: 10.0,
            w2: 10.0,
        },
    ));
    let base_loads = model.load_cases[0].member.len();

    let cmd = || CopyStory {
        from: StoryId(1),
        to: vec![StoryId(2)],
        targets: CopyTargets {
            loads: true,
            ..Default::default()
        },
        overwrite: true,
    };
    let mut stack = UndoStack::new();
    assert!(stack.run(&mut model, Box::new(cmd())));
    assert_eq!(model.load_cases[0].member.len(), base_loads + 1);

    let report = cmd().preview(&model);
    assert_eq!(report.loads_copied, 1);
    assert_eq!(report.loads_removed, 1, "複製先の手入力荷重を取り除く");
    assert!(stack.run(&mut model, Box::new(cmd())));
    assert_eq!(
        model.load_cases[0].member.len(),
        base_loads + 1,
        "2 回実行しても荷重は二重にならない"
    );
}

fn remove_third_floor_slabs(model: &mut Model) {
    let levels: std::collections::HashMap<SlabId, f64> = model
        .slabs
        .iter()
        .filter_map(|sl| {
            let n = *sl.boundary_nodes(model)?.first()?;
            Some((sl.id, model.nodes[n.index()].coord[2]))
        })
        .collect();
    model.retain_slabs(|sl| !(7000.0..8000.0).contains(&levels[&sl.id]));
    model.floor_regions.clear();
}

/// 床の複製で、同じ床を「新規」と「更新」に二重計上しない。
#[test]
fn test_copy_story_counts_new_slabs_once() {
    use crate::{CopyStory, CopyTargets};
    use sepika_core::frame_gen::{frame_model, FrameSpec};
    use sepika_core::ids::StoryId;
    use sepika_core::model::{AreaLoad, SlabUsage};

    let mut model = frame_model(&FrameSpec::default()).unwrap();
    remove_third_floor_slabs(&mut model);
    assign_node_stories(&mut model);
    for sl in &mut model.slabs {
        sl.plate.usage = Some(SlabUsage::Office);
        sl.plate.loads = vec![AreaLoad {
            kind: "仕上".into(),
            value: 0.6,
        }];
    }
    assert!(model.validate().is_ok(), "{:?}", model.validate());

    let cmd = CopyStory {
        from: StoryId(1),
        to: vec![StoryId(2)],
        targets: CopyTargets {
            slabs: true,
            loads: true,
            ..Default::default()
        },
        overwrite: true,
    };
    let report = cmd.preview(&model);
    assert_eq!(report.slabs_created, 2, "3F へ床を 2 枚作る");
    assert_eq!(report.slabs_updated, 0, "作ったばかりの床は更新に数えない");

    let mut stack = UndoStack::new();
    assert!(stack.run(&mut model, Box::new(cmd)));
    let new_slabs: Vec<&sepika_core::model::Slab> = model
        .slabs
        .iter()
        .filter(|sl| {
            (model.nodes[sl.boundary_nodes(&model).unwrap()[0].index()].coord[2] - 7500.0).abs()
                < 1.0
        })
        .collect();
    assert_eq!(new_slabs.len(), 2);
    assert!(new_slabs
        .iter()
        .all(|sl| sl.plate.usage == Some(SlabUsage::Office)));
    assert!(new_slabs.iter().all(|sl| sl.plate.loads.len() == 1));
    assert!(model.validate().is_ok(), "{:?}", model.validate());
}

/// コピー先に同じ境界の「版なし」割当領域があるとき、階コピーはその領域を
/// 再利用する（境界が重複する領域を増やさず `validate` が通る）。
#[test]
fn test_copy_story_reuses_no_plate_region() {
    use crate::{CopyStory, CopyTargets};
    use sepika_core::frame_gen::{frame_model, FrameSpec};
    use sepika_core::ids::StoryId;
    use sepika_core::model::PlateAssignment;

    let mut model = frame_model(&FrameSpec::default()).unwrap();
    remove_third_floor_slabs(&mut model);
    assign_node_stories(&mut model);

    let no_plate_ids: Vec<_> = model
        .floor_assignment_regions
        .regions
        .iter()
        .filter(|region| {
            region.assignment.is_unset()
                && model
                    .floor_assignment_region_nodes(region.id)
                    .and_then(|nodes| nodes.first().copied())
                    .and_then(|n| model.nodes.get(n.index()))
                    .is_some_and(|n| (n.coord[2] - 7500.0).abs() < 1.0)
        })
        .map(|region| region.id)
        .collect();
    assert!(!no_plate_ids.is_empty(), "3F に未設定の割当領域がある");
    for id in &no_plate_ids {
        model
            .floor_assignment_regions
            .get_mut(*id)
            .expect("直前に集めた ID")
            .assignment = PlateAssignment::NoPlate;
    }
    assert!(model.validate().is_ok(), "{:?}", model.validate());
    let regions_before = model.floor_assignment_regions.regions.len();

    let cmd = CopyStory {
        from: StoryId(1),
        to: vec![StoryId(2)],
        targets: CopyTargets {
            slabs: true,
            loads: true,
            ..Default::default()
        },
        overwrite: true,
    };
    let mut stack = UndoStack::new();
    assert!(stack.run(&mut model, Box::new(cmd)));
    assert!(
        model.validate().is_ok(),
        "重複境界の割当領域が生じない: {:?}",
        model.validate()
    );
    assert_eq!(
        model.floor_assignment_regions.regions.len(),
        regions_before,
        "割当領域を増やさず既存の版なし領域を再利用する"
    );
    for id in &no_plate_ids {
        assert!(
            model
                .floor_assignment_regions
                .get(*id)
                .is_some_and(|region| region.assignment.plate().is_some()),
            "版なし領域が床板へ割り当て直される"
        );
    }
}

/// 上書きが真なら、複製元の「無い」状態も写す（複製先の余分を削除・解除する）。
///
/// 複製は複製元の状態をそのまま写す操作なので、複製元に床が無い位置の床、
/// 複製元が断面を持たない相手の断面は、複製先から取り除く。
#[test]
fn test_copy_story_overwrite_mirrors_absence() {
    use crate::{CopyStory, CopyTargets};
    use sepika_core::frame_gen::{frame_model, FrameSpec};
    use sepika_core::ids::StoryId;

    let mut model = frame_model(&FrameSpec::default()).unwrap();
    assign_node_stories(&mut model);
    let doomed = model
        .slabs
        .iter()
        .find(|sl| {
            (model.nodes[sl.boundary_nodes(&model).unwrap()[0].index()].coord[2] - 4000.0).abs()
                < 1.0
        })
        .map(|sl| sl.id)
        .expect("2F に床がある");
    crate::DeleteSlab { id: doomed }.apply(&mut model);
    let slabs_3f = |m: &Model| {
        m.slabs
            .iter()
            .filter(|sl| {
                (m.nodes[sl.boundary_nodes(m).unwrap()[0].index()].coord[2] - 7500.0).abs() < 1.0
            })
            .count()
    };
    assert_eq!(slabs_3f(&model), 2, "3F には床が 2 枚ある");
    let sec_id = SectionId(model.sections.len() as u32);
    let mut c1 = bare_section(sec_id, None);
    c1.name = "C1".into();
    c1.frame_use = Some(sepika_core::model::FrameSectionUse::Girder);
    c1.floor = Some("3F".into());
    model.sections.push(c1);
    let members_3f: Vec<sepika_core::ids::ElemId> = model
        .elements
        .iter()
        .filter(|e| model.member_story(e) == Some(StoryId(2)))
        .map(|e| e.id)
        .collect();
    for id in &members_3f {
        model.elements[id.index()].section = Some(sec_id);
    }
    assert!(model.validate().is_ok(), "{:?}", model.validate());

    let cmd = CopyStory {
        from: StoryId(1),
        to: vec![StoryId(2)],
        targets: CopyTargets {
            sections: true,
            slabs: true,
            ..Default::default()
        },
        overwrite: true,
    };
    let report = cmd.preview(&model);
    assert_eq!(report.slabs_deleted, 1, "2F に無い位置の 3F の床を消す");
    assert_eq!(
        report.sections_cleared,
        members_3f.len(),
        "2F が未割当なので 3F の断面を外す"
    );
    assert!(report.removes_input());

    let mut stack = UndoStack::new();
    assert!(stack.run(&mut model, Box::new(cmd)));
    assert_eq!(slabs_3f(&model), 1);
    assert!(members_3f
        .iter()
        .all(|id| model.elements[id.index()].section.is_none()));
    assert!(model.validate().is_ok(), "{:?}", model.validate());

    stack.undo(&mut model);
    assert_eq!(slabs_3f(&model), 2);
    assert!(members_3f
        .iter()
        .all(|id| model.elements[id.index()].section == Some(sec_id)));
}

/// 上書きが偽なら、複製先の既存には触れない（削除も置換もしない）。
#[test]
fn test_copy_story_without_overwrite_keeps_existing() {
    use crate::{CopyStory, CopyTargets};
    use sepika_core::frame_gen::{frame_model, FrameSpec};
    use sepika_core::ids::StoryId;
    use sepika_core::model::{MemberLoad, MemberLoadKind};

    let mut model = frame_model(&FrameSpec::default()).unwrap();
    assign_node_stories(&mut model);
    let girder_of = |m: &Model, story: StoryId| {
        m.elements
            .iter()
            .find(|e| {
                m.member_story(e) == Some(story)
                    && m.nodes[e.nodes[0].index()].coord[2] == m.nodes[e.nodes[1].index()].coord[2]
                    && m.nodes[e.nodes[0].index()].coord[1] == 0.0
                    && m.nodes[e.nodes[1].index()].coord[1] == 0.0
                    && m.nodes[e.nodes[0].index()].coord[0] == 0.0
            })
            .map(|e| e.id)
            .expect("大梁がある")
    };
    let load = |elem, w| {
        MemberLoad::manual(
            elem,
            [0.0, 0.0, -1.0],
            MemberLoadKind::Distributed {
                a: 0.0,
                b: 6000.0,
                w1: w,
                w2: w,
            },
        )
    };
    let g2 = girder_of(&model, StoryId(1));
    let g3 = girder_of(&model, StoryId(2));
    model.load_cases[0].member.push(load(g2, 10.0));
    model.load_cases[0].member.push(load(g3, 99.0));

    let cmd = CopyStory {
        from: StoryId(1),
        to: vec![StoryId(2)],
        targets: CopyTargets {
            loads: true,
            ..Default::default()
        },
        overwrite: false,
    };
    let report = cmd.preview(&model);
    assert_eq!(report.loads_removed, 0, "既存の荷重は消さない");
    assert_eq!(report.loads_copied, 0, "既に荷重がある相手へは載せない");

    let mut stack = UndoStack::new();
    assert!(!stack.run(&mut model, Box::new(cmd)), "変更がないので Noop");
    let kept = model.load_cases[0]
        .member
        .iter()
        .find(|l| l.elem == g3)
        .expect("3F の荷重が残る");
    assert!(matches!(
        kept.kind,
        MemberLoadKind::Distributed { w1, .. } if (w1 - 99.0).abs() < 1e-9
    ));
}

#[test]
fn copying_a_story_slab_rejects_dangling_attributes_before_generating_boundary_beams() {
    use sepika_core::model::{HysteresisModel, MemberDetailAttr, RcBeamReference, Story};

    let mut model = seeded_model(6, 0);
    for (i, z_mm) in [3000.0, 6000.0].into_iter().enumerate() {
        let story = StoryId(i as u32);
        model.stories.push(Story::new(
            story,
            format!("{}F", i + 1),
            Some(z_mm),
            Some(0.0),
        ));
        for (node, (x_mm, y_mm)) in
            model.nodes[i * 3..i * 3 + 3]
                .iter_mut()
                .zip([(0.0, 0.0), (4000.0, 0.0), (0.0, 4000.0)])
        {
            node.coord = [x_mm, y_mm, z_mm];
            node.story = Some(story);
        }
    }
    model.add_enclosed_slab_from_nodes(&[NodeId(0), NodeId(1), NodeId(2)], SlabPlate::default());
    let command = || CopyStory {
        from: StoryId(0),
        to: vec![StoryId(1)],
        targets: CopyTargets {
            slabs: true,
            ..Default::default()
        },
        overwrite: false,
    };
    let new_beam = ElemId(3);
    assert!(model.element(new_beam).is_none());
    let mut valid = model.clone();
    assert!(!command().apply(&mut valid).is_noop());
    assert_eq!(valid.slabs.len(), 2);
    assert_eq!(
        valid.element(new_beam).unwrap().nodes.as_slice(),
        &[NodeId(3), NodeId(4)]
    );

    let mut dangling_damper = model.clone();
    dangling_damper.set_damper_props(new_beam, Some(Default::default()));
    let mut dangling_hysteresis = model.clone();
    dangling_hysteresis.set_member_hysteresis_th(new_beam, Some(HysteresisModel::Retrograde));
    dangling_hysteresis.set_member_rc_beam_reference(
        new_beam,
        Some(RcBeamReference::AntisymmetricHalfMemberWithoutAxialForce),
    );
    model
        .member_detail_attrs
        .push(MemberDetailAttr::new(new_beam));

    for (mut model, expected) in [
        (dangling_hysteresis, "部材の履歴則指定 -> 部材 3"),
        (model, "部材の付帯情報（継手・ハンチ） -> 部材 3"),
        (dangling_damper, "制振ダンパー属性 -> 部材 3"),
    ] {
        let before = model.clone();
        let inverse = command().apply(&mut model);
        let reason = inverse.rejection().unwrap();
        assert!(reason.contains(expected), "{reason}");
        assert!(model.eq_ignoring_dofmap(&before));

        let mut stack = UndoStack::new();
        assert!(!stack.run(&mut model, Box::new(command())));
        assert_eq!(stack.last_error(), Some(reason));
        assert_eq!(stack.revision(), 0);
        assert!(model.eq_ignoring_dofmap(&before));
    }
}

/// 上書きが真でも、複製元の平面の外にある複製先の床には手を触れない。
///
/// セットバックや張り出しのある建物で、複製元と関係のない場所が消えるのを防ぐ。
#[test]
fn test_copy_story_overwrite_keeps_slabs_outside_source_plan() {
    use crate::{CopyStory, CopyTargets};
    use sepika_core::frame_gen::{frame_model, FrameSpec};
    use sepika_core::ids::StoryId;
    use sepika_core::model::Node;

    let mut model = frame_model(&FrameSpec {
        with_slabs: false,
        ..FrameSpec::default()
    })
    .unwrap();
    let mut extra = Vec::new();
    for (x, y) in [(0.0, -6000.0), (6000.0, -6000.0)] {
        let id = NodeId(model.nodes.len() as u32);
        model.nodes.push(Node {
            id,
            coord: [x, y, 7500.0],
            restraint: Dof6Mask::FREE,
            mass: None,
            story: None,
            support_spring: None,
        });
        extra.push(id);
    }
    let corner = |x: f64, y: f64| {
        model
            .nodes
            .iter()
            .find(|n| {
                (n.coord[0] - x).abs() < 1.0
                    && (n.coord[1] - y).abs() < 1.0
                    && (n.coord[2] - 7500.0).abs() < 1.0
            })
            .map(|n| n.id)
            .expect("3F の節点がある")
    };
    let b = vec![extra[0], extra[1], corner(6000.0, 0.0), corner(0.0, 0.0)];
    model.add_enclosed_slab_from_nodes(
        &b,
        SlabPlate {
            top_reinforcement: None,
            section: None,
            loads: Vec::new(),
            usage: None,
            method: sepika_core::model::DistributionMethod::TriTrapezoid,
            one_way: None,
        },
    );
    assign_node_stories(&mut model);
    assert!(model.validate().is_ok(), "{:?}", model.validate());

    let cmd = CopyStory {
        from: StoryId(1),
        to: vec![StoryId(2)],
        targets: CopyTargets {
            slabs: true,
            ..Default::default()
        },
        overwrite: true,
    };
    let report = cmd.preview(&model);
    assert_eq!(
        report.slabs_deleted, 0,
        "複製元の平面の外にある床は消さない"
    );
}

/// 同じ符号＋階の断面が既にあれば使い回し、寸法が違えば名指しする。
#[test]
fn test_copy_story_reports_mismatched_existing_section() {
    use crate::{CopyStory, CopyTargets};
    use sepika_core::frame_gen::{frame_model, FrameSpec};
    use sepika_core::ids::StoryId;

    let mut model = frame_model(&FrameSpec::default()).unwrap();
    assign_node_stories(&mut model);
    let id_2f = SectionId(model.sections.len() as u32);
    let mut c1_2f = bare_section(id_2f, None);
    c1_2f.name = "C1".into();
    c1_2f.floor = Some("2F".into());
    c1_2f.area = 1000.0;
    model.sections.push(c1_2f);
    let id_3f = SectionId(model.sections.len() as u32);
    let mut c1_3f = bare_section(id_3f, None);
    c1_3f.name = "C1".into();
    c1_3f.floor = Some("3F".into());
    c1_3f.area = 500.0;
    model.sections.push(c1_3f);
    for e in model
        .elements
        .iter()
        .filter(|e| model.member_story(e) == Some(StoryId(1)))
        .map(|e| e.id)
        .collect::<Vec<_>>()
    {
        model.elements[e.index()].section = Some(id_2f);
    }

    let cmd = CopyStory {
        from: StoryId(1),
        to: vec![StoryId(2)],
        targets: CopyTargets {
            sections: true,
            ..Default::default()
        },
        overwrite: true,
    };
    let report = cmd.preview(&model);
    assert_eq!(report.sections_created, 0, "既存の C1 (3F) を使い回す");
    assert_eq!(report.sections_reused, 1);
    assert_eq!(report.mismatched_sections, vec!["C1 (3F)".to_string()]);

    // 中身は書き換えない（対象範囲の外の部材まで変わってしまうため）。
    cmd.apply(&mut model);
    assert_eq!(model.sections[id_3f.index()].area, 500.0);
}

/// 材長の違う相手（階高の違う柱）へ部材荷重を配るとき、載荷区間を材長へ合わせる。
///
/// 全長載荷は複製先の材長へ合わせ、部分載荷は位置をそのまま写す。収まらないものは
/// 配らずに数える。そのまま写すと `gauss_dist` が形状関数を材外へ外挿し、等価節点力が
/// 黙って誤る。
#[test]
fn test_copy_story_fits_member_load_to_target_length() {
    use crate::{CopyStory, CopyTargets};
    use sepika_core::frame_gen::{frame_model, FrameSpec};
    use sepika_core::ids::StoryId;
    use sepika_core::model::{MemberLoad, MemberLoadKind};

    let mut model = frame_model(&FrameSpec::default()).unwrap();
    assign_node_stories(&mut model);
    let column_of = |m: &Model, story: StoryId| {
        m.elements
            .iter()
            .find(|e| {
                m.member_story(e) == Some(story)
                    && m.nodes[e.nodes[0].index()].coord[0] == 0.0
                    && m.nodes[e.nodes[0].index()].coord[1] == 0.0
                    && m.nodes[e.nodes[1].index()].coord[0] == 0.0
                    && m.nodes[e.nodes[1].index()].coord[1] == 0.0
            })
            .map(|e| e.id)
            .expect("柱がある")
    };
    let c2 = column_of(&model, StoryId(1));
    let c3 = column_of(&model, StoryId(2));
    assert_eq!(model.member_length(&model.elements[c2.index()]), 4000.0);
    assert_eq!(model.member_length(&model.elements[c3.index()]), 3500.0);

    let lc = &mut model.load_cases[0];
    lc.member.push(MemberLoad::full_length_uniform(
        c2,
        [1.0, 0.0, 0.0],
        4000.0,
        1.0,
    ));
    lc.member.push(MemberLoad::manual(
        c2,
        [1.0, 0.0, 0.0],
        MemberLoadKind::Point {
            a: 2000.0,
            p: 100.0,
        },
    ));
    lc.member.push(MemberLoad::manual(
        c2,
        [1.0, 0.0, 0.0],
        MemberLoadKind::Point {
            a: 3800.0,
            p: 100.0,
        },
    ));

    for kind in [
        MemberLoadKind::Point { a: 3500.0, p: 0.0 },
        MemberLoadKind::Point { a: 3500.5, p: 1.0 },
        MemberLoadKind::Point { a: 3501.5, p: 1.0 },
        MemberLoadKind::Distributed {
            a: 0.0,
            b: 3500.0,
            w1: 1.0,
            w2: -1.0,
        },
        MemberLoadKind::Distributed {
            a: 0.0,
            b: 3500.5,
            w1: 1.0,
            w2: -1.0,
        },
        MemberLoadKind::Distributed {
            a: 0.0,
            b: 3501.5,
            w1: 0.0,
            w2: 0.0,
        },
    ] {
        model.load_cases[0]
            .member
            .push(MemberLoad::manual(c2, [1.0, 0.0, 0.0], kind));
    }

    let cmd = CopyStory {
        from: StoryId(1),
        to: vec![StoryId(2)],
        targets: CopyTargets {
            loads: true,
            ..Default::default()
        },
        overwrite: true,
    };
    let report = cmd.preview(&model);
    assert_eq!(report.loads_copied, 4, "端点と固定分布は保持する");
    assert_eq!(report.loads_unfit, 5, "+0.5/+1.5 mm は点・分布とも配らない");
    assert!(report.summary().contains("5"));

    let before = model.clone();
    let mut stack = UndoStack::new();
    assert!(stack.run(&mut model, Box::new(cmd)));
    let copied: Vec<&MemberLoad> = model.load_cases[0]
        .member
        .iter()
        .filter(|l| l.elem == c3)
        .collect();
    assert_eq!(copied.len(), 4);
    assert!(copied.iter().any(|l| matches!(
        l.kind,
        MemberLoadKind::Distributed { a, b, .. } if a == 0.0 && (b - 3500.0).abs() < 1e-9
    )));
    assert!(copied
        .iter()
        .any(|l| matches!(l.kind, MemberLoadKind::Point { a, .. } if (a - 2000.0).abs() < 1e-9)));
    assert!(copied.iter().all(|l| match l.kind {
        MemberLoadKind::Point { a, .. } => a <= 3500.0,
        MemberLoadKind::Distributed { b, .. } => b <= 3500.0,
    }));
    let after = model.clone();
    stack.undo(&mut model);
    assert!(model.eq_ignoring_dofmap(&before));
    stack.redo(&mut model);
    assert!(model.eq_ignoring_dofmap(&after));
}

/// 同じ構面のブレースと大梁を、材端の XY だけでは区別できない。
///
/// 階内の相対高さで区別するため、1FL→2FL のブレースは 2FL の大梁と別のキーになり、
/// 断面が誤って入れ替わらない。
#[test]
fn test_copy_story_distinguishes_brace_from_girder() {
    use crate::{CopyStory, CopyTargets};
    use sepika_core::frame_gen::{frame_model, FrameSpec};
    use sepika_core::ids::StoryId;
    use sepika_core::model::{ElementKind, EndCondition, ForceRegime, LocalAxis};

    let mut model = frame_model(&FrameSpec::default()).unwrap();
    let node_at = |m: &Model, x: f64, z: f64| {
        m.nodes
            .iter()
            .find(|n| {
                (n.coord[0] - x).abs() < 1.0 && n.coord[1] == 0.0 && (n.coord[2] - z).abs() < 1.0
            })
            .map(|n| n.id)
            .expect("節点がある")
    };
    for (z0, z1) in [(0.0, 4000.0), (4000.0, 7500.0)] {
        let id = sepika_core::ids::ElemId(model.elements.len() as u32);
        model.elements.push(ElementData {
            id,
            kind: ElementKind::Brace {
                tension_only: false,
            },
            nodes: smallvec![node_at(&model, 0.0, z0), node_at(&model, 6000.0, z1)],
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
    assign_node_stories(&mut model);
    assert!(model.validate().is_ok(), "{:?}", model.validate());

    let brace_2f = model
        .elements
        .iter()
        .find(|e| {
            matches!(e.kind, ElementKind::Brace { .. }) && model.member_story(e) == Some(StoryId(1))
        })
        .map(|e| e.id)
        .expect("2F のブレース");
    let sec = SectionId(model.sections.len() as u32);
    let mut br = bare_section(sec, None);
    br.frame_use = Some(sepika_core::model::FrameSectionUse::Brace);
    br.name = "BR1".into();
    br.floor = Some("2F".into());
    model.sections.push(br);
    model.elements[brace_2f.index()].section = Some(sec);

    let cmd = CopyStory {
        from: StoryId(1),
        to: vec![StoryId(2)],
        targets: CopyTargets {
            sections: true,
            ..Default::default()
        },
        overwrite: true,
    };
    let mut stack = UndoStack::new();
    assert!(stack.run(&mut model, Box::new(cmd)));

    let brace_3f = model
        .elements
        .iter()
        .find(|e| {
            matches!(e.kind, ElementKind::Brace { .. }) && model.member_story(e) == Some(StoryId(2))
        })
        .expect("3F のブレース");
    let assigned = brace_3f.section.expect("ブレースへ断面が付く");
    assert_eq!(model.sections[assigned.index()].name, "BR1");
    assert_eq!(
        model.sections[assigned.index()].floor.as_deref(),
        Some("3F")
    );
    let girders_3f: Vec<&ElementData> = model
        .elements
        .iter()
        .filter(|e| {
            matches!(e.kind, ElementKind::Beam)
                && model.member_story(e) == Some(StoryId(2))
                && model.nodes[e.nodes[0].index()].coord[2]
                    == model.nodes[e.nodes[1].index()].coord[2]
        })
        .collect();
    assert!(!girders_3f.is_empty());
    assert!(
        girders_3f.iter().all(|e| e.section.is_none()),
        "大梁へブレースの断面が入らない"
    );
}

/// 床の断面参照が複製先の階の断面へ読み替わる（符号＋階の識別に合わせる）。
#[test]
fn test_copy_story_remaps_slab_section_to_target_floor() {
    use crate::{CopyStory, CopyTargets};
    use sepika_core::frame_gen::{frame_model, FrameSpec};
    use sepika_core::ids::StoryId;

    let mut model = frame_model(&FrameSpec::default()).unwrap();
    remove_third_floor_slabs(&mut model);
    model.sections[0].floor = Some("2F".into());
    assign_node_stories(&mut model);
    assert!(model.validate().is_ok(), "{:?}", model.validate());

    let cmd = CopyStory {
        from: StoryId(1),
        to: vec![StoryId(2)],
        targets: CopyTargets {
            slabs: true,
            ..Default::default()
        },
        overwrite: true,
    };
    let mut stack = UndoStack::new();
    assert!(stack.run(&mut model, Box::new(cmd)));

    let new_slabs: Vec<&sepika_core::model::Slab> = model
        .slabs
        .iter()
        .filter(|sl| {
            (model.nodes[sl.boundary_nodes(&model).unwrap()[0].index()].coord[2] - 7500.0).abs()
                < 1.0
        })
        .collect();
    assert_eq!(new_slabs.len(), 2);
    for sl in &new_slabs {
        let sec = sl.section().expect("床へ断面が付く");
        assert_eq!(model.sections[sec.index()].floor.as_deref(), Some("3F"));
        assert_eq!(model.sections[sec.index()].name, "S15");
    }
}

/// 床の削除を伴う回でも、新しく作った床を「新規」と「更新」で二重に数えない。
///
/// 床の削除は `FloorRegionId` を繰り上げるため、添字の閾値では新旧を見分けられない。
#[test]
fn test_copy_story_counts_new_slabs_once_with_deletion() {
    use crate::{CopyStory, CopyTargets};
    use sepika_core::frame_gen::{frame_model, FrameSpec};
    use sepika_core::ids::StoryId;
    use sepika_core::model::{AreaLoad, SlabUsage};

    let mut model = frame_model(&FrameSpec::default()).unwrap();
    assign_node_stories(&mut model);
    let pick = |m: &Model, z: f64, x0: f64| {
        m.slabs
            .iter()
            .find(|sl| {
                let b = sl.boundary_nodes(m).unwrap();
                let zs = m.nodes[b[0].index()].coord[2];
                let xmin = b
                    .iter()
                    .map(|n| m.nodes[n.index()].coord[0])
                    .fold(f64::INFINITY, f64::min);
                (zs - z).abs() < 1.0 && (xmin - x0).abs() < 1.0
            })
            .map(|sl| sl.id)
            .expect("床がある")
    };
    let doomed = pick(&model, 4000.0, 0.0);
    crate::DeleteSlab { id: doomed }.apply(&mut model);
    let doomed3 = pick(&model, 7500.0, 6000.0);
    crate::DeleteSlab { id: doomed3 }.apply(&mut model);
    for sl in &mut model.slabs {
        sl.plate.usage = Some(SlabUsage::Office);
        sl.plate.loads = vec![AreaLoad {
            kind: "仕上".into(),
            value: 0.6,
        }];
    }

    let cmd = CopyStory {
        from: StoryId(1),
        to: vec![StoryId(2)],
        targets: CopyTargets {
            slabs: true,
            loads: true,
            ..Default::default()
        },
        overwrite: true,
    };
    let report = cmd.preview(&model);
    assert_eq!(report.slabs_deleted, 1, "2F に無い位置の 3F の床を消す");
    assert_eq!(report.slabs_created, 1, "2F にあって 3F に無い床を作る");
    assert_eq!(
        report.slabs_updated, 0,
        "作ったばかりの床は更新に数えない（削除で ID が繰り上がっても）"
    );
}

/// 座標が丸めの境目にあっても、許容差 1 mm 以内なら対応が取れる。
#[test]
fn test_copy_story_matches_across_rounding_boundary() {
    use crate::{CopyStory, CopyTargets};
    use sepika_core::frame_gen::{frame_model, FrameSpec};
    use sepika_core::ids::StoryId;

    let mut model = frame_model(&FrameSpec {
        with_slabs: false,
        ..FrameSpec::default()
    })
    .unwrap();
    for n in &mut model.nodes {
        if (n.coord[2] - 7500.0).abs() < 1.0 && n.coord[0] == 6000.0 {
            n.coord[0] = 6000.4;
        }
    }
    for n in &mut model.nodes {
        if (n.coord[2] - 4000.0).abs() < 1.0 && n.coord[0] == 6000.0 {
            n.coord[0] = 5999.6;
        }
    }
    assign_node_stories(&mut model);

    let sec = SectionId(model.sections.len() as u32);
    let mut g1 = bare_section(sec, None);
    g1.name = "G1".into();
    g1.floor = Some("2F".into());
    model.sections.push(g1);
    let girder_2f = model
        .elements
        .iter()
        .find(|e| {
            model.member_story(e) == Some(StoryId(1))
                && model.nodes[e.nodes[0].index()].coord[2]
                    == model.nodes[e.nodes[1].index()].coord[2]
                && model.nodes[e.nodes[0].index()].coord[1] == 0.0
                && model.nodes[e.nodes[1].index()].coord[1] == 0.0
                && model.nodes[e.nodes[0].index()].coord[0] == 0.0
        })
        .map(|e| e.id)
        .expect("2F の大梁");
    model.elements[girder_2f.index()].section = Some(sec);

    let cmd = CopyStory {
        from: StoryId(1),
        to: vec![StoryId(2)],
        targets: CopyTargets {
            sections: true,
            ..Default::default()
        },
        overwrite: true,
    };
    let report = cmd.preview(&model);
    assert!(
        report.sections_assigned > 0,
        "0.4 mm のずれでも対応が取れる: {report:?}"
    );
}

/// `kind` で小梁または間柱の `SecondaryMember` を生成する（テスト用ヘルパー）。
fn make_sm(
    id: u32,
    kind: sepika_core::model::SecondaryMemberKind,
) -> sepika_core::model::SecondaryMember {
    sepika_core::model::SecondaryMember {
        display_local_axis: None,
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        gravity_end_shares: None,
        id: sepika_core::ids::SecondaryMemberId(id),
        kind,
        ends: sepika_core::model::SecondaryMemberEnds::Detached([
            [f64::from(id) * 1000.0, 0.0, 0.0],
            [f64::from(id + 1) * 1000.0, 0.0, 0.0],
        ]),
        section: None,
        name: format!("SM{id}"),
    }
}

/// CFT 角形断面を末尾へ追加し、その ID を返す（テスト用ヘルパー）。
fn push_cft_section(model: &mut Model) -> SectionId {
    let id = SectionId(model.sections.len() as u32);
    model.sections.push(
        sepika_core::section_shape::SectionShape::CftBox {
            corner_r: Some(0.0),
            height: 400.0,
            width: 400.0,
            thick: 16.0,
            horizontal_thick: 16.0,
        }
        .to_section(id, "CFT".into()),
    );
    model.sections[id.index()].frame_use = Some(sepika_core::model::FrameSectionUse::Column);
    id
}

/// 形状を持たない鋼材断面を末尾へ追加し、その ID を返す（テスト用ヘルパー）。
fn push_steel_section(model: &mut Model) -> SectionId {
    let id = SectionId(model.sections.len() as u32);
    let mut section = bare_section(id, None);
    section.name = "S".into();
    model.sections.push(section);
    id
}

#[test]
fn 未割当小梁と間柱を削除してundo_redoできる() {
    use sepika_core::model::SecondaryMemberKind;
    let mut model = seeded_model(4, 1);
    let mut stack = UndoStack::new();

    stack.run(
        &mut model,
        Box::new(AddUnassignedBeam {
            sm: make_sm(0, SecondaryMemberKind::Beam),
        }),
    );
    stack.run(
        &mut model,
        Box::new(AddUnassignedBeam {
            sm: make_sm(1, SecondaryMemberKind::Beam),
        }),
    );
    assert_eq!(model.unassigned_beams.len(), 2);

    stack.run(&mut model, Box::new(DeleteUnassignedBeam { index: 0 }));
    assert_eq!(model.unassigned_beams.len(), 1);
    assert_eq!(model.unassigned_beams[0].name, "SM1");

    stack.undo(&mut model);
    assert_eq!(model.unassigned_beams.len(), 2);
    assert!(model.validate().is_ok());
    stack.redo(&mut model);
    assert_eq!(model.unassigned_beams.len(), 1);

    let post = make_sm(2, SecondaryMemberKind::Post);
    assert!(stack.run(&mut model, Box::new(AddUnassignedPost { sm: post.clone() }),));
    assert!(stack.run(&mut model, Box::new(DeleteUnassignedPost { index: 0 })));
    assert!(model.unassigned_posts.is_empty());
    stack.undo(&mut model);
    assert_eq!(model.unassigned_posts, [post]);
    stack.redo(&mut model);
    assert!(model.unassigned_posts.is_empty());
}

/// 床領域小梁リストの全置換と undo。
#[test]
fn set_floor_region_secondary_beams_roundtrip() {
    use sepika_core::model::SecondaryMemberKind;
    let mut model = seeded_model(4, 1);
    model.floor_regions.push(FloorRegion::new(
        FloorRegionId(0),
        vec![NodeId(0), NodeId(1)],
    ));
    let beam = make_sm(1, SecondaryMemberKind::Beam);
    let mut stack = UndoStack::new();
    stack.run(
        &mut model,
        Box::new(SetFloorRegionSecondaryBeams {
            region: FloorRegionId(0),
            beams: vec![beam.clone()],
        }),
    );
    assert_eq!(model.floor_regions[0].secondary_beams, vec![beam]);
    stack.undo(&mut model);
    assert!(model.floor_regions[0].secondary_beams.is_empty());
}

/// 領域リストを空にすると実体は未割当へ移る（削除しない）。
#[test]
fn set_floor_region_secondary_beams_empty_moves_to_unassigned() {
    use sepika_core::model::SecondaryMemberKind;
    let mut model = seeded_model(4, 1);
    model.floor_regions.push(FloorRegion::new(
        FloorRegionId(0),
        vec![NodeId(0), NodeId(1)],
    ));
    let beam = make_sm(0, SecondaryMemberKind::Beam);
    model.floor_regions[0].secondary_beams.push(beam.clone());
    let mut stack = UndoStack::new();
    assert!(stack.run(
        &mut model,
        Box::new(SetFloorRegionSecondaryBeams {
            region: FloorRegionId(0),
            beams: vec![],
        }),
    ));
    assert!(model.floor_regions[0].secondary_beams.is_empty());
    assert_eq!(model.unassigned_beams, vec![beam.clone()]);
    stack.undo(&mut model);
    assert_eq!(model.floor_regions[0].secondary_beams, vec![beam]);
    assert!(model.unassigned_beams.is_empty());
}

/// 同じ端点の小梁を未割当へ重ねると Noop。
#[test]
fn add_unassigned_beam_rejects_duplicate_endpoints() {
    use sepika_core::model::SecondaryMemberKind;
    let mut model = seeded_model(4, 1);
    let sm = make_sm(0, SecondaryMemberKind::Beam);
    model.unassigned_beams.push(sm.clone());
    let mut stack = UndoStack::new();
    assert!(!stack.run(&mut model, Box::new(AddUnassignedBeam { sm }),));
    assert_eq!(model.unassigned_beams.len(), 1);
}

/// 壁領域間柱リストの全置換と undo。
#[test]
fn set_wall_region_posts_roundtrip() {
    use sepika_core::model::SecondaryMemberKind;
    let mut model = seeded_model(4, 1);
    model
        .wall_regions
        .push(sepika_core::model::WallRegion::new(WallRegionId(0), vec![]));
    let post = make_sm(0, SecondaryMemberKind::Post);
    let mut stack = UndoStack::new();
    stack.run(
        &mut model,
        Box::new(SetWallRegionPosts {
            region: WallRegionId(0),
            posts: vec![post.clone()],
        }),
    );
    assert_eq!(model.wall_regions[0].posts, vec![post]);
    stack.undo(&mut model);
    assert!(model.wall_regions[0].posts.is_empty());
}

/// 端部支持条件の変更を適用し、取り消せる。
#[test]
fn set_secondary_member_end_support_applies_and_undoes() {
    use sepika_core::model::SecondaryMemberKind;
    let mut model = seeded_model(4, 1);
    model
        .unassigned_beams
        .push(make_sm(0, SecondaryMemberKind::Beam));
    let mut stack = UndoStack::new();
    let applied = stack.run(
        &mut model,
        Box::new(SetSecondaryMemberEndSupport {
            member: sepika_core::ids::SecondaryMemberId(0),
            end_support: [
                sepika_core::model::EndSupport::Supported,
                sepika_core::model::EndSupport::Free,
            ],
        }),
    );
    assert!(applied);
    assert!(
        model.unassigned_beams[0].is_cantilever(),
        "自由端を指定すると片持ちへ再解決する"
    );

    stack.undo(&mut model);
    assert!(!model.unassigned_beams[0].is_cantilever());
}

/// 支持未解決（`Detached`）の二次部材でも「支持-支持」を指定するとアンカーを
/// 再解決して復旧し、同条件扱いの Noop にならない。
#[test]
fn set_secondary_member_end_support_recovers_detached() {
    use sepika_core::model::{EndSupport, SecondaryMemberEnds, SecondaryMemberKind};
    let mut model = seeded_model(4, 1);
    model
        .unassigned_beams
        .push(make_sm(0, SecondaryMemberKind::Beam));
    assert!(
        model.unassigned_beams[0].is_detached(),
        "前提: 支持未解決の部材"
    );

    let mut stack = UndoStack::new();
    let applied = stack.run(
        &mut model,
        Box::new(SetSecondaryMemberEndSupport {
            member: sepika_core::ids::SecondaryMemberId(0),
            end_support: [EndSupport::Supported, EndSupport::Supported],
        }),
    );
    assert!(applied, "Detached を同条件扱いせず再解決する");
    assert!(
        matches!(
            model.unassigned_beams[0].ends,
            SecondaryMemberEnds::Supported(_)
        ),
        "支持部材アンカーへ再解決される: {:?}",
        model.unassigned_beams[0].ends
    );
    assert!(model.validate().is_ok(), "{:?}", model.validate());

    stack.undo(&mut model);
    assert!(
        model.unassigned_beams[0].is_detached(),
        "undo で Detached へ戻る"
    );
}

/// 存在しない二次部材 ID の端部支持条件変更は Noop。
#[test]
fn set_secondary_member_end_support_is_noop_for_unknown_member() {
    use sepika_core::model::EndSupport;
    let mut model = seeded_model(4, 1);
    let mut stack = UndoStack::new();
    let applied = stack.run(
        &mut model,
        Box::new(SetSecondaryMemberEndSupport {
            member: sepika_core::ids::SecondaryMemberId(99),
            end_support: [EndSupport::Supported, EndSupport::Free],
        }),
    );
    assert!(!applied, "存在しない部材には適用しない");
}

/// Post を床領域小梁リストへ入れると Noop。
#[test]
fn set_floor_region_secondary_beams_rejects_post() {
    use sepika_core::model::SecondaryMemberKind;
    let mut model = seeded_model(4, 1);
    model.floor_regions.push(FloorRegion::new(
        FloorRegionId(0),
        vec![NodeId(0), NodeId(1)],
    ));
    let mut stack = UndoStack::new();
    assert!(!stack.run(
        &mut model,
        Box::new(SetFloorRegionSecondaryBeams {
            region: FloorRegionId(0),
            beams: vec![make_sm(0, SecondaryMemberKind::Post)],
        }),
    ));
    assert!(model.floor_regions[0].secondary_beams.is_empty());
}

/// 床領域内小梁の断面変更。
#[test]
fn set_floor_region_beam_section() {
    use sepika_core::model::SecondaryMemberKind;
    let mut model = seeded_model(4, 1);
    model.sections.push(bare_section(SectionId(0), None));
    model.sections[0].frame_use = Some(sepika_core::model::FrameSectionUse::Beam);
    model.floor_regions.push(FloorRegion::new(
        FloorRegionId(0),
        vec![NodeId(0), NodeId(1)],
    ));
    model.floor_regions[0]
        .secondary_beams
        .push(make_sm(0, SecondaryMemberKind::Beam));
    let mut stack = UndoStack::new();
    stack.run(
        &mut model,
        Box::new(SetFloorRegionBeamSection {
            region: FloorRegionId(0),
            index: 0,
            section: Some(SectionId(0)),
        }),
    );
    assert_eq!(
        model.floor_regions[0].secondary_beams[0].section,
        Some(SectionId(0))
    );
}

/// CFT 断面の小梁への断面変更は Noop で、断面は変わらない。
#[test]
fn set_floor_region_beam_section_rejects_cft() {
    use sepika_core::model::SecondaryMemberKind;
    let mut model = seeded_model(4, 1);
    push_cft_section(&mut model);
    model.floor_regions.push(FloorRegion::new(
        FloorRegionId(0),
        vec![NodeId(0), NodeId(1)],
    ));
    model.floor_regions[0]
        .secondary_beams
        .push(make_sm(0, SecondaryMemberKind::Beam));
    let mut stack = UndoStack::new();
    let applied = stack.run(
        &mut model,
        Box::new(SetFloorRegionBeamSection {
            region: FloorRegionId(0),
            index: 0,
            section: Some(SectionId(0)),
        }),
    );
    assert!(!applied, "CFT 断面は小梁へ設定しない");
    assert_eq!(model.floor_regions[0].secondary_beams[0].section, None);
}

/// 階コピーでも Column 用途に一致しない主架構線材へ CFT 断面を割り当てない。
#[test]
fn test_copy_story_rejects_horizontal_primary_cft() {
    use crate::{CopyStory, CopyTargets};
    use sepika_core::frame_gen::{frame_model, FrameSpec};
    use sepika_core::ids::StoryId;

    let mut model = frame_model(&FrameSpec::default()).unwrap();
    assign_node_stories(&mut model);
    let cft = push_cft_section(&mut model);
    model.sections[cft.index()].frame_use = Some(sepika_core::model::FrameSectionUse::Girder);
    model.sections[cft.index()].floor = Some("2F".into());
    let source = model
        .elements
        .iter()
        .find(|e| {
            model.member_story(e) == Some(StoryId(1))
                && e.kind == ElementKind::Beam
                && !sepika_core::geom::is_vertical_axis(
                    model.nodes[e.nodes[0].index()].coord,
                    model.nodes[e.nodes[1].index()].coord,
                )
        })
        .expect("2F の水平 Beam がある")
        .id;
    model.elements[source.index()].section = Some(cft);
    let cmd = CopyStory {
        from: StoryId(1),
        to: vec![StoryId(2)],
        targets: CopyTargets {
            sections: true,
            ..Default::default()
        },
        overwrite: true,
    };
    let report = cmd.preview(&model);
    assert!(!report.changed());
    let reason = report.rejection.unwrap();
    assert!(reason.contains("CFT"), "{reason}");
    let mut stack = UndoStack::new();
    assert!(!stack.run(&mut model, Box::new(cmd)));
    assert_eq!(stack.last_error(), Some(reason.as_str()));
    assert!(model
        .elements
        .iter()
        .find(|e| {
            model.member_story(e) == Some(StoryId(2))
                && e.kind == ElementKind::Beam
                && !sepika_core::geom::is_vertical_axis(
                    model.nodes[e.nodes[0].index()].coord,
                    model.nodes[e.nodes[1].index()].coord,
                )
                && e.section.is_some_and(|id| {
                    matches!(
                        model.sections[id.index()].shape,
                        Some(
                            sepika_core::section_shape::SectionShape::CftBox { .. }
                                | sepika_core::section_shape::SectionShape::CftPipe { .. }
                        )
                    )
                })
        })
        .is_none());
}

#[test]
fn copy_story_reports_resolved_use_mismatch_and_preserves_target_assignment() {
    use crate::{CopyStory, CopyTargets};
    use sepika_core::frame_gen::{frame_model, FrameSpec};
    use sepika_core::ids::StoryId;

    let mut model = frame_model(&FrameSpec::default()).unwrap();
    assign_node_stories(&mut model);
    let source = model
        .elements
        .iter()
        .find(|e| {
            model.member_story(e) == Some(StoryId(1))
                && e.kind == ElementKind::Beam
                && !sepika_core::geom::is_vertical_axis(
                    model.nodes[e.nodes[0].index()].coord,
                    model.nodes[e.nodes[1].index()].coord,
                )
        })
        .expect("2F の水平 Beam がある")
        .clone();
    let plan = |model: &Model, element: &ElementData| {
        let mut points: Vec<[f64; 2]> = element
            .nodes
            .iter()
            .map(|&id| {
                let coord = model.nodes[id.index()].coord;
                [coord[0], coord[1]]
            })
            .collect();
        points.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
        points
    };
    let target = model
        .elements
        .iter()
        .find(|e| {
            model.member_story(e) == Some(StoryId(2)) && plan(&model, e) == plan(&model, &source)
        })
        .expect("3F の対応する Beam がある")
        .id;

    let source_section = push_steel_section(&mut model);
    model.sections[source_section.index()].name = "階コピー検証".into();
    model.sections[source_section.index()].floor = Some(model.stories[1].name.clone());
    let reused = push_steel_section(&mut model);
    model.sections[reused.index()].name = "階コピー検証".into();
    model.sections[reused.index()].floor = Some(model.stories[2].name.clone());
    model.sections[reused.index()].frame_use = Some(sepika_core::model::FrameSectionUse::Column);
    let target_section = push_steel_section(&mut model);
    model.elements[source.id.index()].section = Some(source_section);
    model.elements[target.index()].section = Some(target_section);

    let cmd = CopyStory {
        from: StoryId(1),
        to: vec![StoryId(2)],
        targets: CopyTargets {
            sections: true,
            ..Default::default()
        },
        overwrite: true,
    };
    assert!(model.validate().is_ok());
    let report = cmd.preview(&model);
    assert_eq!(report.sections_rejected, 1, "{report:?}");
    let expected = |message: &str| {
        message.contains(&format!("ElemId({})", target.0))
            && message.contains("「大梁」から「柱」")
            && message.contains("明示解除")
    };
    assert!(expected(&report.summary()), "{report:?}");
    assert_eq!(model.elements[target.index()].section, Some(target_section));

    let skip = CopyStory {
        overwrite: false,
        to: cmd.to.clone(),
        ..cmd
    };
    let mut stack = UndoStack::new();
    assert!(!stack.run(&mut model, Box::new(cmd)));
    assert!(expected(stack.last_error().unwrap()));
    assert!(!stack.can_undo());
    assert_eq!(skip.preview(&model).sections_rejected, 0);
    assert!(!stack.run(&mut model, Box::new(skip)));
    assert_eq!(model.elements[target.index()].section, Some(target_section));
}

/// Column 用途の主架構 Beam には、水平・傾斜を問わず CFT 断面を割り当てる。
#[test]
fn set_element_section_allows_column_cft_for_horizontal_and_inclined_beam() {
    let mut model = seeded_model(2, 1);
    let cft = push_cft_section(&mut model);
    model.sections[cft.index()].frame_use = Some(sepika_core::model::FrameSectionUse::Column);
    let mut stack = UndoStack::new();
    assert!(stack.run(
        &mut model,
        Box::new(SetElementSection {
            elem: ElemId(0),
            section: Some(cft),
        }),
    ));
    model.elements[0].section = None;
    model.nodes[1].coord = [1000.0, 0.0, 1000.0];
    assert!(stack.run(
        &mut model,
        Box::new(SetElementSection {
            elem: ElemId(0),
            section: Some(cft),
        }),
    ));
}

#[test]
fn set_element_section_rejects_cft_for_non_column_use_or_kind() {
    for frame_use in [
        None,
        Some(sepika_core::model::FrameSectionUse::Girder),
        Some(sepika_core::model::FrameSectionUse::Brace),
    ] {
        let mut model = seeded_model(2, 1);
        let cft = push_cft_section(&mut model);
        model.sections[cft.index()].frame_use = frame_use;
        let mut stack = UndoStack::new();
        assert!(!stack.run(
            &mut model,
            Box::new(SetElementSection {
                elem: ElemId(0),
                section: Some(cft),
            }),
        ));
    }

    for kind in [
        ElementKind::Brace {
            tension_only: false,
        },
        ElementKind::Wall,
    ] {
        let mut model = seeded_model(2, 1);
        model.elements[0].kind = kind;
        let cft = push_cft_section(&mut model);
        model.sections[cft.index()].frame_use = Some(sepika_core::model::FrameSectionUse::Column);
        let mut stack = UndoStack::new();
        assert!(!stack.run(
            &mut model,
            Box::new(SetElementSection {
                elem: ElemId(0),
                section: Some(cft),
            }),
        ));
    }
}

#[test]
fn add_member_rejects_horizontal_cft_but_allows_column_and_unassigned() {
    let mut model = seeded_model(2, 1);
    model.nodes.push(Node {
        id: NodeId(2),
        coord: [0.0, 0.0, 3000.0],
        restraint: Dof6Mask::FREE,
        mass: None,
        story: None,
        support_spring: None,
    });
    let cft = push_cft_section(&mut model);
    model.sections[cft.index()].frame_use = Some(sepika_core::model::FrameSectionUse::Girder);
    let pipe = SectionId(model.sections.len() as u32);
    model.sections.push(
        sepika_core::section_shape::SectionShape::CftPipe {
            outer_dia: 400.0,
            thick: 16.0,
        }
        .to_section(pipe, "CFTP".into()),
    );
    let member = |id: u32, nodes: (NodeId, NodeId), section: Option<SectionId>| ElementData {
        id: ElemId(id),
        kind: ElementKind::Beam,
        nodes: smallvec![nodes.0, nodes.1],
        section,
        local_axis: LocalAxis {
            ref_vector: [1.0, 0.0, 0.0],
        },
        end_cond: [EndCondition::Fixed, EndCondition::Fixed],
        force_regime: ForceRegime::default(),
        rigid_zone: Default::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    };
    let mut stack = UndoStack::new();
    assert!(!stack.run(
        &mut model,
        Box::new(AddMember {
            elem: member(1, (NodeId(0), NodeId(1)), Some(cft)),
        }),
    ));
    assert_eq!(model.elements.len(), 1);

    model.sections[cft.index()].frame_use = Some(sepika_core::model::FrameSectionUse::Column);
    model.sections[pipe.index()].frame_use = Some(sepika_core::model::FrameSectionUse::Column);
    assert!(stack.run(
        &mut model,
        Box::new(AddMember {
            elem: member(1, (NodeId(0), NodeId(2)), Some(pipe)),
        }),
    ));
    let steel = push_steel_section(&mut model);
    assert!(stack.run(
        &mut model,
        Box::new(AddMember {
            elem: member(2, (NodeId(0), NodeId(1)), Some(steel)),
        }),
    ));
    assert!(stack.run(
        &mut model,
        Box::new(AddMember {
            elem: member(3, (NodeId(0), NodeId(1)), None),
        }),
    ));
    assert_eq!(model.elements[2].section, Some(steel));
    assert_eq!(model.elements[3].section, None);
}

/// CFT 断面の間柱への断面変更は Noop で、断面は変わらない。
#[test]
fn set_wall_region_post_section_rejects_cft() {
    use sepika_core::model::{SecondaryMemberKind, WallRegion};
    let mut model = seeded_model(4, 1);
    model.sections.push(
        sepika_core::section_shape::SectionShape::CftPipe {
            outer_dia: 400.0,
            thick: 12.0,
        }
        .to_section(SectionId(0), "CFT".into()),
    );
    model
        .wall_regions
        .push(WallRegion::new(WallRegionId(0), vec![NodeId(0), NodeId(1)]));
    model.wall_regions[0]
        .posts
        .push(make_sm(0, SecondaryMemberKind::Post));
    let mut stack = UndoStack::new();
    let applied = stack.run(
        &mut model,
        Box::new(SetWallRegionPostSection {
            region: WallRegionId(0),
            index: 0,
            section: Some(SectionId(0)),
        }),
    );
    assert!(!applied, "CFT 断面は間柱へ設定しない");
    assert_eq!(model.wall_regions[0].posts[0].section, None);
}

/// 鋼材断面は間柱へ設定できる。
#[test]
fn set_wall_region_post_section_accepts_steel() {
    use sepika_core::model::{SecondaryMemberKind, WallRegion};
    let mut model = seeded_model(4, 1);
    model.sections.push(bare_section(SectionId(0), None));
    model.sections[0].frame_use = Some(sepika_core::model::FrameSectionUse::Post);
    model
        .wall_regions
        .push(WallRegion::new(WallRegionId(0), vec![NodeId(0), NodeId(1)]));
    model.wall_regions[0]
        .posts
        .push(make_sm(0, SecondaryMemberKind::Post));
    let mut stack = UndoStack::new();
    let applied = stack.run(
        &mut model,
        Box::new(SetWallRegionPostSection {
            region: WallRegionId(0),
            index: 0,
            section: Some(SectionId(0)),
        }),
    );
    assert!(applied, "鋼材断面は間柱へ設定できる");
    assert_eq!(model.wall_regions[0].posts[0].section, Some(SectionId(0)));
}

/// CFT 断面の未割当小梁は追加できない（Noop）。
#[test]
fn add_unassigned_beam_rejects_cft_section() {
    use sepika_core::model::SecondaryMemberKind;
    let mut model = seeded_model(4, 1);
    let cft = push_cft_section(&mut model);
    let mut sm = make_sm(0, SecondaryMemberKind::Beam);
    sm.section = Some(cft);
    let mut stack = UndoStack::new();
    assert!(!stack.run(&mut model, Box::new(AddUnassignedBeam { sm })));
    assert!(model.unassigned_beams.is_empty());
}

/// CFT 断面の未割当間柱は追加できない（Noop）。
#[test]
fn add_unassigned_post_rejects_cft_section() {
    use sepika_core::model::SecondaryMemberKind;
    let mut model = seeded_model(4, 1);
    let cft = push_cft_section(&mut model);
    let mut sm = make_sm(0, SecondaryMemberKind::Post);
    sm.section = Some(cft);
    let mut stack = UndoStack::new();
    assert!(!stack.run(&mut model, Box::new(AddUnassignedPost { sm })));
    assert!(model.unassigned_posts.is_empty());
}

/// 鋼材断面の未割当小梁は従来どおり追加できる（CFT 判定で有効な入力を弾かない）。
#[test]
fn add_unassigned_beam_accepts_steel_section() {
    use sepika_core::model::SecondaryMemberKind;
    let mut model = seeded_model(4, 1);
    let steel = push_steel_section(&mut model);
    model.sections[steel.index()].frame_use = Some(sepika_core::model::FrameSectionUse::Beam);
    let mut sm = make_sm(0, SecondaryMemberKind::Beam);
    sm.section = Some(steel);
    let mut stack = UndoStack::new();
    assert!(stack.run(&mut model, Box::new(AddUnassignedBeam { sm })));
    assert_eq!(model.unassigned_beams.len(), 1);
}

/// CFT 断面を含む床領域小梁リストは置換できない（Noop）。
#[test]
fn set_floor_region_secondary_beams_rejects_cft_section() {
    use sepika_core::model::SecondaryMemberKind;
    let mut model = seeded_model(4, 1);
    let cft = push_cft_section(&mut model);
    model.floor_regions.push(FloorRegion::new(
        FloorRegionId(0),
        vec![NodeId(0), NodeId(1)],
    ));
    let mut beam = make_sm(0, SecondaryMemberKind::Beam);
    beam.section = Some(cft);
    let mut stack = UndoStack::new();
    let applied = stack.run(
        &mut model,
        Box::new(SetFloorRegionSecondaryBeams {
            region: FloorRegionId(0),
            beams: vec![beam],
        }),
    );
    assert!(!applied, "CFT 断面を含む小梁リストは置換しない");
    assert!(model.floor_regions[0].secondary_beams.is_empty());
}

/// CFT 断面を含む壁領域間柱リストは置換できない（Noop）。
#[test]
fn set_wall_region_posts_rejects_cft_section() {
    use sepika_core::model::{SecondaryMemberKind, WallRegion};
    let mut model = seeded_model(4, 1);
    let cft = push_cft_section(&mut model);
    model
        .wall_regions
        .push(WallRegion::new(WallRegionId(0), vec![NodeId(0), NodeId(1)]));
    let mut post = make_sm(0, SecondaryMemberKind::Post);
    post.section = Some(cft);
    let mut stack = UndoStack::new();
    let applied = stack.run(
        &mut model,
        Box::new(SetWallRegionPosts {
            region: WallRegionId(0),
            posts: vec![post],
        }),
    );
    assert!(!applied, "CFT 断面を含む間柱リストは置換しない");
    assert!(model.wall_regions[0].posts.is_empty());
}

/// CFT 断面の二次部材は配置できない（Noop）。
#[test]
fn place_secondary_member_rejects_cft_section() {
    use sepika_core::model::{
        SecondaryMemberAnchor, SecondaryMemberEnds, SecondaryMemberKind, SupportMemberId,
    };
    let mut model = square_with_region();
    model.floor_regions.push(FloorRegion::new(
        FloorRegionId(0),
        vec![NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
    ));
    model.rebuild_floor_assignment_regions();
    let cft = push_cft_section(&mut model);
    let anchor = |elem: u32, position: f64| SecondaryMemberAnchor {
        support: SupportMemberId::Primary(ElemId(elem)),
        position,
    };
    let mut stack = UndoStack::new();
    let applied = stack.run(
        &mut model,
        Box::new(PlaceSecondaryMember {
            parent: SecondaryParent::Floor(FloorRegionId(0)),
            kind: SecondaryMemberKind::Beam,
            ends: SecondaryMemberEnds::Supported([anchor(0, 0.5), anchor(2, 0.5)]),
            section: Some(cft),
            name: "CFT小梁".into(),
        }),
    );
    assert!(!applied, "CFT 断面の二次部材は配置しない");
    assert_eq!(model.beams().count(), 0);
}

/// 鋼材断面の二次部材は従来どおり配置できる。
#[test]
fn place_secondary_member_accepts_steel_section() {
    use sepika_core::model::{
        SecondaryMemberAnchor, SecondaryMemberEnds, SecondaryMemberKind, SupportMemberId,
    };
    let mut model = square_with_region();
    model.floor_regions.push(FloorRegion::new(
        FloorRegionId(0),
        vec![NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
    ));
    model.rebuild_floor_assignment_regions();
    let steel = push_steel_section(&mut model);
    model.sections[steel.index()].frame_use = Some(sepika_core::model::FrameSectionUse::Beam);
    let anchor = |elem: u32, position: f64| SecondaryMemberAnchor {
        support: SupportMemberId::Primary(ElemId(elem)),
        position,
    };
    let mut stack = UndoStack::new();
    let applied = stack.run(
        &mut model,
        Box::new(PlaceSecondaryMember {
            parent: SecondaryParent::Floor(FloorRegionId(0)),
            kind: SecondaryMemberKind::Beam,
            ends: SecondaryMemberEnds::Supported([anchor(0, 0.5), anchor(2, 0.5)]),
            section: Some(steel),
            name: "S小梁".into(),
        }),
    );
    assert!(applied, "鋼材断面の二次部材は配置できる");
    assert_eq!(model.beams().count(), 1);
}

/// 階への複製で未割当小梁が増えること（D6）。
#[test]
fn test_copy_story_secondary_creates_unassigned_beam() {
    use crate::{CopyStory, CopyTargets};
    use sepika_core::frame_gen::{frame_model, FrameSpec};
    use sepika_core::ids::StoryId;

    let mut model = frame_model(&FrameSpec::default()).unwrap();
    assign_node_stories(&mut model);
    let n2f: Vec<NodeId> = model
        .nodes
        .iter()
        .filter(|n| n.story == Some(StoryId(1)))
        .map(|n| n.id)
        .collect();
    let first = model.nodes[n2f[0].index()].coord;
    let diagonal = n2f
        .iter()
        .map(|n| model.nodes[n.index()].coord)
        .find(|p| p[0] != first[0] && p[1] != first[1])
        .unwrap();
    let ends = sepika_core::model::SecondaryMemberEnds::Detached([first, diagonal]);
    model
        .unassigned_beams
        .push(sepika_core::model::SecondaryMember {
            display_local_axis: None,
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            gravity_end_shares: None,
            id: sepika_core::ids::SecondaryMemberId(0),
            kind: sepika_core::model::SecondaryMemberKind::Beam,
            ends,
            section: None,
            name: "J1".into(),
        });
    assert!(model.validate().is_ok(), "前提: {:?}", model.validate());

    let command = || {
        Box::new(CopyStory {
            from: StoryId(1),
            to: vec![StoryId(2)],
            targets: CopyTargets {
                secondary: true,
                ..Default::default()
            },
            overwrite: true,
        })
    };
    let mut duplicate = model.clone();
    duplicate.unassigned_beams[0].ends = sepika_core::model::SecondaryMemberEnds::Detached([
        first,
        model.nodes[n2f[1].index()].coord,
    ]);
    let before = duplicate.clone();
    let preview = command().preview(&duplicate);
    assert!(preview.summary().contains("完全に重複"));
    let mut stack = UndoStack::new();
    assert!(!stack.run(&mut duplicate, command()));
    assert!(duplicate.eq_ignoring_dofmap(&before));
    assert!(!stack.can_undo());

    let section = push_steel_section(&mut model);
    model.sections[section.index()].frame_use = Some(sepika_core::model::FrameSectionUse::Beam);
    model.sections[section.index()].floor = Some("2F".into());
    let conflicting_section = push_steel_section(&mut model);
    model.sections[conflicting_section.index()].floor = Some("3F".into());
    model.unassigned_beams[0].section = Some(section);
    let before = model.clone();
    let preview = command().preview(&model);
    assert_eq!(preview.secondary_created, 1);
    assert_eq!(preview.sections_rejected, 1);
    let reason = preview.summary();
    for label in ["3F の新規小梁", "S (3F)", "大梁", "一致しません"] {
        assert!(reason.contains(label), "{reason}");
    }

    assert!(stack.run(&mut model, command()), "{:?}", stack.last_error());
    assert_eq!(model.unassigned_beams.len(), 2, "3F へ 1 本複製される");
    assert_eq!(model.unassigned_beams[1].section, None);
    assert_eq!(model.sections, before.sections);
    assert!(model.validate().is_ok(), "{:?}", model.validate());

    let copied = model.clone();
    stack.undo(&mut model);
    assert!(model.eq_ignoring_dofmap(&before));
    stack.redo(&mut model);
    assert!(model.eq_ignoring_dofmap(&copied));
}

/// 階コピーで新規作成する二次部材にも CFT 割当拒否を適用する。
#[test]
fn test_copy_story_rejects_secondary_cft() {
    use crate::{CopyStory, CopyTargets};
    use sepika_core::frame_gen::{frame_model, FrameSpec};
    use sepika_core::ids::StoryId;
    use sepika_core::model::{SecondaryMember, SecondaryMemberEnds, SecondaryMemberKind};

    let mut model = frame_model(&FrameSpec::default()).unwrap();
    assign_node_stories(&mut model);
    let n2f: Vec<NodeId> = model
        .nodes
        .iter()
        .filter(|n| n.story == Some(StoryId(1)))
        .map(|n| n.id)
        .collect();
    let cft = push_cft_section(&mut model);
    model.unassigned_beams.push(SecondaryMember {
        display_local_axis: None,
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        gravity_end_shares: None,
        id: sepika_core::ids::SecondaryMemberId(0),
        kind: SecondaryMemberKind::Beam,
        ends: SecondaryMemberEnds::Detached([
            model.nodes[n2f[0].index()].coord,
            model.nodes[n2f[1].index()].coord,
        ]),
        section: Some(cft),
        name: "CFT小梁".into(),
    });
    let cmd = CopyStory {
        from: StoryId(1),
        to: vec![StoryId(2)],
        targets: CopyTargets {
            secondary: true,
            sections: true,
            ..Default::default()
        },
        overwrite: true,
    };
    let before = model.clone();
    let mut stack = UndoStack::new();
    assert!(!stack.run(&mut model, Box::new(cmd)));
    assert!(stack.last_error().unwrap().contains("CFT"));
    assert!(model.eq_ignoring_dofmap(&before));
    assert!(!stack.can_undo());
}

#[test]
fn test_copy_story_overwrite_incompatible_slab_keeps_existing_section() {
    use crate::{CopyStory, CopyTargets};
    use sepika_core::frame_gen::{frame_model, FrameSpec};
    use sepika_core::ids::StoryId;

    let mut model = frame_model(&FrameSpec::default()).unwrap();
    assign_node_stories(&mut model);
    let section = model.sections[0].id;
    model.sections[0].floor = Some("2F".into());
    let conflict = push_steel_section(&mut model);
    model.sections[conflict.index()].name = model.sections[0].name.clone();
    model.sections[conflict.index()].floor = Some("3F".into());
    let target_section = push_steel_section(&mut model);
    model.sections[target_section.index()].frame_use =
        Some(sepika_core::model::FrameSectionUse::Slab);
    let source_slab = model
        .slabs
        .iter()
        .find(|slab| {
            slab.boundary_nodes(&model).is_some_and(|nodes| {
                nodes
                    .iter()
                    .all(|node| model.nodes[node.index()].story == Some(StoryId(1)))
            })
        })
        .expect("2F の床板がある")
        .id;
    let target_slab = model
        .slabs
        .iter()
        .find(|slab| {
            slab.boundary_nodes(&model).is_some_and(|nodes| {
                nodes
                    .iter()
                    .all(|node| model.nodes[node.index()].story == Some(StoryId(2)))
            })
        })
        .expect("3F の床板がある")
        .id;
    model.slabs[source_slab.index()].plate.section = Some(section);
    model.slabs[target_slab.index()].plate.section = Some(target_section);

    let cmd = CopyStory {
        from: StoryId(1),
        to: vec![StoryId(2)],
        targets: CopyTargets {
            sections: true,
            ..Default::default()
        },
        overwrite: true,
    };
    let preview = cmd.preview(&model);
    assert!(preview.sections_rejected >= 1);
    assert_eq!(preview.sections_cleared, 0);
    let mut stack = UndoStack::new();
    stack.run(&mut model, Box::new(cmd));
    assert_eq!(
        model.slabs[target_slab.index()].plate.section,
        Some(target_section)
    );
}

/// 大梁の材軸中間へアンカーした（端に節点を持たない）二次部材は複製できない。
/// 黙って消さず、見送り件数へ計上して理由を見せる。
#[test]
fn test_copy_story_counts_midspan_secondary_as_skipped() {
    use crate::{CopyStory, CopyTargets};
    use sepika_core::frame_gen::{frame_model, FrameSpec};
    use sepika_core::ids::StoryId;
    use sepika_core::model::SecondaryMemberEnds;

    let mut model = frame_model(&FrameSpec::default()).unwrap();
    assign_node_stories(&mut model);

    let tol = sepika_core::geom::MEMBER_AXIS_TOL_MM;
    let mut mids: Vec<sepika_core::model::SecondaryMemberAnchor> = Vec::new();
    for e in &model.elements {
        if e.kind != ElementKind::Beam || e.nodes.len() != 2 {
            continue;
        }
        let (Some(n0), Some(n1)) = (model.node(e.nodes[0]), model.node(e.nodes[1])) else {
            continue;
        };
        if (n0.coord[2] - n1.coord[2]).abs() > 1.0 {
            continue;
        }
        let mid = [
            (n0.coord[0] + n1.coord[0]) / 2.0,
            (n0.coord[1] + n1.coord[1]) / 2.0,
            n0.coord[2],
        ];
        if model
            .nodes
            .iter()
            .any(|n| sepika_core::geom::vec3::dist(n.coord, mid) <= tol)
        {
            continue;
        }
        let level_story = model
            .nodes
            .iter()
            .find(|n| (n.coord[2] - mid[2]).abs() <= tol)
            .and_then(|n| n.story);
        if level_story != Some(StoryId(1)) {
            continue;
        }
        if let Some(anchor) = model.resolve_point_anchor(mid, None) {
            mids.push(anchor);
        }
        if mids.len() == 2 {
            break;
        }
    }
    assert_eq!(mids.len(), 2, "前提: 材軸中間アンカーを 2 つ採れること");
    assert_ne!(mids[0].support, mids[1].support, "別々の大梁に載る");
    model
        .unassigned_beams
        .push(sepika_core::model::SecondaryMember {
            display_local_axis: None,
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            gravity_end_shares: None,
            id: sepika_core::ids::SecondaryMemberId(0),
            kind: sepika_core::model::SecondaryMemberKind::Beam,
            ends: SecondaryMemberEnds::Supported([mids[0], mids[1]]),
            section: None,
            name: "JM".into(),
        });
    assert!(model.validate().is_ok(), "前提: {:?}", model.validate());

    let report = CopyStory {
        from: StoryId(1),
        to: vec![StoryId(2)],
        targets: CopyTargets {
            secondary: true,
            ..Default::default()
        },
        overwrite: true,
    }
    .preview(&model);
    assert!(
        report.skipped >= 1,
        "材軸中間アンカーの二次部材を見送り件数へ計上する: {report:?}"
    );
    assert_eq!(
        report.secondary_created, 0,
        "端に節点が無いため複製は作らない"
    );
}

/// 床領域は大梁の区画（`rebuild_floor_regions` が結び直す）であり、床板の
/// 複製操作の対象外。もし複製が床領域へ誤って波及すると、2F の小梁登録が
/// 3F の床領域にも紛れ込み、床荷重を二重に拾う。
#[test]
fn test_copy_story_slab_copy_does_not_touch_floor_regions() {
    use crate::{CopyStory, CopyTargets};
    use sepika_core::frame_gen::{frame_model, FrameSpec};
    use sepika_core::ids::StoryId;

    let mut model = frame_model(&FrameSpec::default()).unwrap();
    assign_node_stories(&mut model);
    let n2f: Vec<NodeId> = model
        .nodes
        .iter()
        .filter(|n| n.story == Some(StoryId(1)))
        .map(|n| n.id)
        .collect();
    let beam = sepika_core::model::SecondaryMember {
        display_local_axis: None,
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        gravity_end_shares: None,
        id: sepika_core::ids::SecondaryMemberId(0),
        kind: sepika_core::model::SecondaryMemberKind::Beam,
        ends: sepika_core::model::SecondaryMemberEnds::Detached([
            model.nodes[n2f[0].index()].coord,
            model.nodes[n2f[1].index()].coord,
        ]),
        section: None,
        name: "J1".into(),
    };
    let src = model
        .floor_regions
        .iter()
        .position(|fr| fr.boundary.iter().all(|n| n2f.contains(n)))
        .expect("2F に床領域がある");
    model.floor_regions[src].secondary_beams = vec![beam];
    let n3f: Vec<NodeId> = model
        .nodes
        .iter()
        .filter(|n| n.story == Some(StoryId(2)))
        .map(|n| n.id)
        .collect();
    let doomed: Vec<SlabId> = model
        .slabs
        .iter()
        .filter(|sl| {
            sl.boundary_nodes(&model)
                .is_some_and(|b| b.iter().all(|n| n3f.contains(n)))
        })
        .map(|sl| sl.id)
        .collect();
    model.retain_slabs(|sl| !doomed.contains(&sl.id));
    assert!(model.validate().is_ok(), "前提: {:?}", model.validate());
    let regions_before = model.floor_regions.clone();
    let slabs_before = model.slabs.len();

    let mut stack = UndoStack::new();
    assert!(stack.run(
        &mut model,
        Box::new(CopyStory {
            from: StoryId(1),
            to: vec![StoryId(2)],
            targets: CopyTargets {
                slabs: true,
                ..Default::default()
            },
            overwrite: true,
        }),
    ));
    assert!(model.slabs.len() > slabs_before, "3F の床板が作られる");
    assert_eq!(
        model.floor_regions, regions_before,
        "床板の複製は床領域（小梁登録を含む）に触れない"
    );
    assert!(model.validate().is_ok(), "{:?}", model.validate());
}

/// 取り付く床板を追加し、undo で消える。取付き先が実在しない節点なら Noop。
#[test]
fn test_add_attached_slab_roundtrip() {
    use sepika_core::ids::NodeId;
    use sepika_core::model::{LoadTransfer, RegionAnchor, SlabPlate};

    let mut model = Model::default();
    for i in 0..2u32 {
        model.nodes.push(sepika_core::model::Node {
            id: NodeId(i),
            coord: [i as f64 * 4000.0, 0.0, 0.0],
            restraint: Default::default(),
            mass: None,
            story: None,
            support_spring: None,
        });
    }
    model.elements.push(sepika_core::model::ElementData {
        id: sepika_core::ids::ElemId(0),
        kind: sepika_core::model::ElementKind::Beam,
        nodes: vec![NodeId(0), NodeId(1)].into(),
        section: None,
        local_axis: sepika_core::model::LocalAxis {
            ref_vector: [0.0, 0.0, 1.0],
        },
        end_cond: [sepika_core::model::EndCondition::Fixed; 2],
        force_regime: sepika_core::model::ForceRegime::default(),
        rigid_zone: Default::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    });
    let mut undo = UndoStack::default();

    for extent in [[1500.0, 1500.0], [1000.0, 1000.0]] {
        let cmd = crate::AddAttachedSlab {
            anchor: RegionAnchor::Line {
                nodes: [NodeId(0), NodeId(1)],
                span: [0.0, 1.0],
                transfer: LoadTransfer::Anchor,
            },
            extent,
            plate: SlabPlate::default(),
        };
        assert!(undo.run(&mut model, Box::new(cmd)));
        assert_eq!(model.slabs.len(), 1);
        assert!(model.slabs[0].is_attached());
        assert!(model.slabs[0].plate.section.is_none());
        match &model.slabs[0].shape {
            sepika_core::model::SlabShape::Attached { extent: actual, .. } => {
                assert_eq!(*actual, extent);
            }
            other => panic!("{other:?}"),
        }
        assert!(model.validate().is_ok(), "{:?}", model.validate());

        undo.undo(&mut model);
        assert!(model.slabs.is_empty(), "undo で消える");
    }

    let bad = crate::AddAttachedSlab {
        anchor: RegionAnchor::Point(NodeId(9)),
        extent: [1000.0, 1000.0],
        plate: SlabPlate::default(),
    };
    assert!(!undo.run(&mut model, Box::new(bad)));
    assert!(model.slabs.is_empty());

    let partial = crate::AddAttachedSlab {
        anchor: RegionAnchor::Line {
            nodes: [NodeId(0), NodeId(1)],
            span: [0.25, 0.75],
            transfer: LoadTransfer::Anchor,
        },
        extent: [1000.0, 1000.0],
        plate: SlabPlate::default(),
    };
    assert!(undo.run(&mut model, Box::new(partial)));
    assert!(model.validate().is_ok(), "{:?}", model.validate());

    let reversed = crate::AddAttachedSlab {
        anchor: RegionAnchor::Line {
            nodes: [NodeId(0), NodeId(1)],
            span: [0.75, 0.25],
            transfer: LoadTransfer::Anchor,
        },
        extent: [1000.0, 1000.0],
        plate: SlabPlate::default(),
    };
    let before = model.slabs.len();
    assert!(!undo.run(&mut model, Box::new(reversed)));
    assert_eq!(model.slabs.len(), before, "逆順の区間は追加されない");
}

/// SetAttachedExtent / SetAttachedAnchor の Noop。
#[test]
fn test_set_attached_extent_and_anchor_noop() {
    use sepika_core::ids::{NodeId, SlabId};
    use sepika_core::model::{LoadTransfer, RegionAnchor, Slab, SlabPlate, SlabShape};

    let mut model = seeded_model(4, 1);
    model.slabs.push(Slab {
        id: SlabId(0),
        shape: SlabShape::Enclosed,
        plate: SlabPlate::default(),
        reference_story: None,
        vertical_eccentricity_mm: None,
        tip_loads: Vec::new(),
    });
    model
        .floor_assignment_regions
        .regions
        .push(sepika_core::model::FloorPlateAssignmentRegion {
            id: sepika_core::ids::FloorPlateAssignmentRegionId(0),
            boundary: vec![
                sepika_core::model::SupportBoundary {
                    support: sepika_core::model::SupportMemberId::Primary(
                        sepika_core::ids::ElemId(0),
                    ),
                    span: [0.0, 0.5],
                };
                3
            ],
            assignment: sepika_core::model::PlateAssignment::Plate(SlabId(0)),
        });
    let mut undo = UndoStack::default();
    assert!(
        !undo.run(
            &mut model,
            Box::new(crate::SetAttachedExtent {
                id: SlabId(0),
                extent: [1500.0, 1500.0],
            })
        ),
        "囲まれ床板への張り出し変更は Noop"
    );
    assert!(
        !undo.run(
            &mut model,
            Box::new(crate::SetAttachedExtent {
                id: SlabId(9),
                extent: [1500.0, 1500.0],
            })
        ),
        "存在しない ID は Noop"
    );

    assert!(undo.run(
        &mut model,
        Box::new(crate::AddAttachedSlab {
            anchor: RegionAnchor::Line {
                nodes: [NodeId(0), NodeId(1)],
                span: [0.0, 1.0],
                transfer: LoadTransfer::Anchor,
            },
            extent: [1000.0, 1000.0],
            plate: SlabPlate::default(),
        })
    ));
    let aid = model.slabs.last().unwrap().id;
    assert!(
        !undo.run(
            &mut model,
            Box::new(crate::SetAttachedExtent {
                id: aid,
                extent: [f64::INFINITY, 1000.0],
            })
        ),
        "非有限の張り出しは Noop"
    );
    assert!(
        !undo.run(
            &mut model,
            Box::new(crate::SetAttachedAnchor {
                id: SlabId(0),
                anchor: RegionAnchor::Point(NodeId(0)),
            })
        ),
        "囲まれ床板への取付き先変更は Noop"
    );
    assert!(
        !undo.run(
            &mut model,
            Box::new(crate::SetAttachedAnchor {
                id: aid,
                anchor: RegionAnchor::Point(NodeId(99)),
            })
        ),
        "欠ける節点は Noop"
    );
    assert!(
        undo.run(
            &mut model,
            Box::new(crate::SetAttachedAnchor {
                id: aid,
                anchor: RegionAnchor::Line {
                    nodes: [NodeId(0), NodeId(1)],
                    span: [0.0, 0.5],
                    transfer: LoadTransfer::Anchor,
                },
            })
        ),
        "部分区間は受け付ける"
    );
    assert!(model.validate().is_ok(), "{:?}", model.validate());
    assert!(
        !undo.run(
            &mut model,
            Box::new(crate::SetAttachedAnchor {
                id: aid,
                anchor: RegionAnchor::Line {
                    nodes: [NodeId(0), NodeId(1)],
                    span: [0.5, 0.5],
                    transfer: LoadTransfer::Anchor,
                },
            })
        ),
        "始端 == 終端（幅0）は Noop"
    );
}

/// SetSlabSection は断面未割当の床板に断面を付け、None で断面を外す。
#[test]
fn test_set_slab_section_sets_and_clears_section() {
    use sepika_core::ids::{SectionId, SlabId};
    use sepika_core::model::{Slab, SlabPlate, SlabShape};

    let mut model = seeded_model(4, 0);
    model.sections.push(bare_section(SectionId(0), None));
    model.sections[0].frame_use = Some(sepika_core::model::FrameSectionUse::Slab);
    model.slabs.push(Slab {
        id: SlabId(0),
        shape: SlabShape::Enclosed,
        plate: SlabPlate::default(),
        reference_story: None,
        vertical_eccentricity_mm: None,
        tip_loads: Vec::new(),
    });
    assert!(model.slabs[0].plate.section.is_none());
    let mut undo = UndoStack::default();
    assert!(
        undo.run(
            &mut model,
            Box::new(crate::SetSlabSection {
                id: SlabId(0),
                section: Some(SectionId(0)),
            })
        ),
        "断面未割当へ断面を付ける"
    );
    assert_eq!(model.slabs[0].section(), Some(SectionId(0)));
    assert!(undo.run(
        &mut model,
        Box::new(crate::SetSlabSection {
            id: SlabId(0),
            section: None,
        })
    ));
    assert!(
        model.slabs[0].plate.section.is_none(),
        "None で断面が外れる"
    );
}

#[test]
fn test_plate_section_commands_reject_cft() {
    use sepika_core::ids::{SectionId, SlabId, WallPlateId};
    use sepika_core::model::{Slab, SlabPlate, SlabShape, WallPlate, WallPlateShape};

    let mut model = seeded_model(4, 0);
    let cft = push_cft_section(&mut model);
    model.slabs.push(Slab {
        id: SlabId(0),
        shape: SlabShape::Enclosed,
        plate: SlabPlate::default(),
        reference_story: None,
        vertical_eccentricity_mm: None,
        tip_loads: Vec::new(),
    });
    model.wall_plates.push(WallPlate {
        src_wall_detailing_confirmed: false,
        src_steel_plate: None,
        dl_support: None,
        self_weight_shares: Vec::new(),
        id: WallPlateId(0),
        shape: WallPlateShape::Enclosed,
        section: None,
        opening_area: 0.0,
        opening_weight: 0.0,
        openings: Vec::new(),
        loads: Vec::new(),
        slit: Default::default(),
    });
    let mut undo = UndoStack::default();
    assert!(!undo.run(
        &mut model,
        Box::new(crate::SetSlabSection {
            id: SlabId(0),
            section: Some(cft),
        })
    ));
    assert!(!undo.run(
        &mut model,
        Box::new(crate::SetWallPlateSection {
            id: WallPlateId(0),
            section: Some(SectionId(cft.0)),
        })
    ));
    assert!(model.slabs[0].section().is_none());
    assert!(model.wall_plates[0].section.is_none());
}

/// 床領域の名前を変更し、undo で戻る。同じ名前・存在しない ID は Noop。
#[test]
fn test_set_floor_region_name_roundtrip() {
    use sepika_core::ids::FloorRegionId;
    use sepika_core::model::FloorRegion;

    let mut model = Model::default();
    model
        .floor_regions
        .push(FloorRegion::new(FloorRegionId(0), Vec::new()));
    let mut undo = UndoStack::default();

    assert!(undo.run(
        &mut model,
        Box::new(crate::SetFloorRegionName {
            id: FloorRegionId(0),
            name: "階段室".into(),
        })
    ));
    assert_eq!(model.floor_regions[0].name, "階段室");
    undo.undo(&mut model);
    assert_eq!(model.floor_regions[0].name, "");

    assert!(!undo.run(
        &mut model,
        Box::new(crate::SetFloorRegionName {
            id: FloorRegionId(0),
            name: String::new(),
        })
    ));
    assert!(!undo.run(
        &mut model,
        Box::new(crate::SetFloorRegionName {
            id: FloorRegionId(9),
            name: "x".into(),
        })
    ));
}

/// 階複製（床板）は取り付く床板を複製せず見送り件数へ数える。
///
/// 床領域（大梁の区画）は `CopyStory` の対象外（`rebuild_floor_regions` が
/// 別途結び直す）。ここでは床板（`Slab`）の複製だけを見る。
#[test]
fn test_copy_story_skips_attached_slabs() {
    use crate::{CopyStory, CopyTargets};
    use sepika_core::frame_gen::{frame_model, FrameSpec};
    use sepika_core::ids::StoryId;
    use sepika_core::model::{LoadTransfer, RegionAnchor, SlabPlate};

    let mut model = frame_model(&FrameSpec::default()).unwrap();
    assign_node_stories(&mut model);

    let src = model
        .slabs
        .iter()
        .position(|sl| {
            let z = model.nodes[sl.boundary_nodes(&model).unwrap()[0].index()].coord[2];
            (3000.0..5000.0).contains(&z)
        })
        .expect("2F の床板");
    let anchor_nodes = {
        let b = model.slabs[src].boundary_nodes(&model).unwrap();
        [b[0], b[1]]
    };
    let mut undo = UndoStack::default();
    assert!(undo.run(
        &mut model,
        Box::new(crate::AddAttachedSlab {
            anchor: RegionAnchor::Line {
                nodes: anchor_nodes,
                span: [0.0, 1.0],
                transfer: LoadTransfer::Anchor,
            },
            extent: [1500.0, 1500.0],
            plate: SlabPlate::default(),
        })
    ));
    assert!(model.validate().is_ok(), "{:?}", model.validate());

    let attached_before = model.slabs.iter().filter(|s| s.is_attached()).count();

    let cmd = CopyStory {
        from: StoryId(1),
        to: vec![StoryId(2)],
        targets: CopyTargets {
            slabs: true,
            ..Default::default()
        },
        overwrite: true,
    };
    let report = cmd.preview(&model);
    assert!(report.skipped > 0, "取り付く床板を見送り件数へ数える");

    undo.run(&mut model, Box::new(cmd));
    assert_eq!(
        model.slabs.iter().filter(|s| s.is_attached()).count(),
        attached_before,
        "取り付く床板は複製しない"
    );
    assert!(model.validate().is_ok(), "{:?}", model.validate());
}

/// 断面未割当の enclosed 床板は複製先でも断面未割当のまま。
#[test]
fn test_copy_story_keeps_sectionless_enclosed_slab() {
    use crate::{CopyStory, CopyTargets};
    use sepika_core::frame_gen::{frame_model, FrameSpec};
    use sepika_core::ids::StoryId;

    let mut model = frame_model(&FrameSpec::default()).unwrap();
    assign_node_stories(&mut model);
    let src_z = model.stories[1].sl_mm().unwrap();
    let src = model
        .slabs
        .iter()
        .position(|sl| {
            sl.boundary_nodes(&model)
                .is_some_and(|b| (model.nodes[b[0].index()].coord[2] - src_z).abs() < 1.0)
        })
        .expect("2F の床板");
    model.slabs[src].plate.section = None;
    let to_z = model.stories[2].sl_mm().unwrap();
    let doomed: Vec<sepika_core::ids::SlabId> = model
        .slabs
        .iter()
        .filter(|sl| {
            sl.boundary_nodes(&model)
                .is_some_and(|b| (model.nodes[b[0].index()].coord[2] - to_z).abs() < 1.0)
        })
        .map(|sl| sl.id)
        .collect();
    for id in doomed.into_iter().rev() {
        crate::DeleteSlab { id }.apply(&mut model);
    }

    let mut undo = UndoStack::default();
    assert!(undo.run(
        &mut model,
        Box::new(CopyStory {
            from: StoryId(1),
            to: vec![StoryId(2)],
            targets: CopyTargets {
                slabs: true,
                ..Default::default()
            },
            overwrite: false,
        })
    ));
    let copied: Vec<_> = model
        .slabs
        .iter()
        .filter(|sl| {
            sl.boundary_nodes(&model)
                .is_some_and(|b| (model.nodes[b[0].index()].coord[2] - to_z).abs() < 1.0)
        })
        .collect();
    assert!(copied.len() >= 2, "複製先にも床板ができる");
    assert_eq!(
        copied
            .iter()
            .filter(|sl| sl.plate.section.is_none())
            .count(),
        1,
        "断面未割当の enclosed 床板は断面が付かないまま複製される"
    );
}

#[test]
fn test_copy_story_rejects_cft_slab_section_and_reports_it() {
    use crate::{CopyStory, CopyTargets};
    use sepika_core::frame_gen::{frame_model, FrameSpec};
    use sepika_core::ids::StoryId;

    let mut model = frame_model(&FrameSpec::default()).unwrap();
    assign_node_stories(&mut model);
    let src_z = model.stories[1].sl_mm().unwrap();
    let src = model
        .slabs
        .iter()
        .position(|sl| {
            sl.boundary_nodes(&model)
                .is_some_and(|b| (model.nodes[b[0].index()].coord[2] - src_z).abs() < 1.0)
        })
        .expect("2F の床板");
    let cft = push_cft_section(&mut model);
    model.slabs[src].plate.section = Some(cft);
    let cmd = CopyStory {
        from: StoryId(1),
        to: vec![StoryId(2)],
        targets: CopyTargets {
            slabs: true,
            ..Default::default()
        },
        overwrite: true,
    };
    let report = cmd.preview(&model);
    assert!(!report.changed());
    let reason = report.rejection.unwrap();
    assert!(reason.contains("CFT"), "{reason}");
    let mut undo = UndoStack::new();
    assert!(!undo.run(&mut model, Box::new(cmd)));
    assert_eq!(undo.last_error(), Some(reason.as_str()));
}

/// 取り付く壁版（`Line` アンカー）を追加し、undo で消える。
/// 取付き先が実在しない節点、または壁の取付き先として使わない `Point` は Noop。
#[test]
fn test_add_attached_wall_plate_roundtrip() {
    use sepika_core::ids::NodeId;
    use sepika_core::model::{LoadTransfer, RegionAnchor};

    let mut model = Model::default();
    for i in 0..2u32 {
        model.nodes.push(sepika_core::model::Node {
            id: NodeId(i),
            coord: [i as f64 * 4000.0, 0.0, 3000.0],
            restraint: Default::default(),
            mass: None,
            story: None,
            support_spring: None,
        });
    }
    let mut undo = UndoStack::default();

    let cmd = crate::AddAttachedWallPlate {
        anchor: RegionAnchor::Line {
            nodes: [NodeId(0), NodeId(1)],
            span: [0.0, 1.0],
            transfer: LoadTransfer::Anchor,
        },
        extent: Some([900.0, 900.0]),
        section: None,
        opening_area: 0.0,
        opening_weight: 0.0,
    };
    assert!(undo.run(&mut model, Box::new(cmd)));
    assert_eq!(model.wall_plates.len(), 1);
    assert!(model.wall_plates[0].is_attached());
    assert!(model.validate().is_ok(), "{:?}", model.validate());

    undo.undo(&mut model);
    assert!(model.wall_plates.is_empty(), "undo で消える");

    let bad = crate::AddAttachedWallPlate {
        anchor: RegionAnchor::Point(NodeId(0)),
        extent: Some([900.0, 900.0]),
        section: None,
        opening_area: 0.0,
        opening_weight: 0.0,
    };
    assert!(!undo.run(&mut model, Box::new(bad)));
    assert!(model.wall_plates.is_empty());

    let reversed = crate::AddAttachedWallPlate {
        anchor: RegionAnchor::Line {
            nodes: [NodeId(0), NodeId(1)],
            span: [0.75, 0.25],
            transfer: LoadTransfer::Anchor,
        },
        extent: Some([900.0, 900.0]),
        section: None,
        opening_area: 0.0,
        opening_weight: 0.0,
    };
    assert!(!undo.run(&mut model, Box::new(reversed)));
    assert!(model.wall_plates.is_empty());

    let dangling = crate::AddAttachedWallPlate {
        anchor: RegionAnchor::Line {
            nodes: [NodeId(0), NodeId(9)],
            span: [0.0, 1.0],
            transfer: LoadTransfer::Anchor,
        },
        extent: Some([900.0, 900.0]),
        section: None,
        opening_area: 0.0,
        opening_weight: 0.0,
    };
    assert!(!undo.run(&mut model, Box::new(dangling)));
    assert!(model.wall_plates.is_empty());
}

/// 取り付く壁版（`FloorRegion` アンカー。自立壁）を追加し、undo で消える。
/// 所属先の床領域が実在しなければ Noop。
#[test]
fn test_add_attached_wall_plate_floor_region_anchor_roundtrip() {
    use sepika_core::ids::NodeId;
    use sepika_core::model::RegionAnchor;

    let mut model = Model::default();
    for i in 0..2u32 {
        model.nodes.push(sepika_core::model::Node {
            id: NodeId(i),
            coord: [i as f64 * 2000.0, 0.0, 3000.0],
            restraint: Default::default(),
            mass: None,
            story: None,
            support_spring: None,
        });
    }
    let mut undo = UndoStack::default();

    // 自立壁が荷重を渡す床領域は保存しないため、床領域が 1 つも無くても作れる
    // （荷重を流せる床の上に載っているかは幾何の問題で、解析前チェックが見る。
    // 判定を 2 か所に分けない）。
    let cmd = crate::AddAttachedWallPlate {
        anchor: RegionAnchor::FloorRegion {
            nodes: [NodeId(0), NodeId(1)],
        },
        extent: Some([2500.0, 2500.0]),
        section: None,
        opening_area: 0.0,
        opening_weight: 0.0,
    };
    assert!(undo.run(&mut model, Box::new(cmd)));
    assert_eq!(model.wall_plates.len(), 1);
    assert!(model.validate().is_ok(), "{:?}", model.validate());

    undo.undo(&mut model);
    assert!(model.wall_plates.is_empty(), "undo で消える");

    let dangling = crate::AddAttachedWallPlate {
        anchor: RegionAnchor::FloorRegion {
            nodes: [NodeId(0), NodeId(9)],
        },
        extent: Some([2500.0, 2500.0]),
        section: None,
        opening_area: 0.0,
        opening_weight: 0.0,
    };
    assert!(!undo.run(&mut model, Box::new(dangling)));
    assert!(model.wall_plates.is_empty());
}

/// SetAttachedWallPlateExtent / SetAttachedWallPlateAnchor の Noop と往復。
#[test]
fn test_set_attached_wall_plate_extent_and_anchor_noop() {
    use sepika_core::ids::{NodeId, WallPlateId};
    use sepika_core::model::{LoadTransfer, RegionAnchor, WallPlate, WallPlateShape};

    let mut model = seeded_model(4, 0);
    for n in &mut model.nodes {
        n.coord[2] = 3000.0;
    }
    model.add_enclosed_wall_plate_from_nodes(
        &[NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
        WallPlate {
            src_wall_detailing_confirmed: false,
            src_steel_plate: None,
            dl_support: None,
            self_weight_shares: Vec::new(),
            id: WallPlateId(0),
            shape: WallPlateShape::Enclosed,
            section: None,
            opening_area: 0.0,
            opening_weight: 0.0,
            openings: vec![],
            loads: vec![],
            slit: Default::default(),
        },
    );
    let mut undo = UndoStack::default();
    assert!(
        !undo.run(
            &mut model,
            Box::new(crate::SetAttachedWallPlateExtent {
                id: WallPlateId(0),
                extent: Some([900.0, 900.0]),
            })
        ),
        "囲まれた壁版への張り出し変更は Noop"
    );
    assert!(
        !undo.run(
            &mut model,
            Box::new(crate::SetAttachedWallPlateExtent {
                id: WallPlateId(9),
                extent: Some([900.0, 900.0]),
            })
        ),
        "存在しない ID は Noop"
    );

    assert!(undo.run(
        &mut model,
        Box::new(crate::AddAttachedWallPlate {
            anchor: RegionAnchor::Line {
                nodes: [NodeId(0), NodeId(1)],
                span: [0.0, 1.0],
                transfer: LoadTransfer::Anchor,
            },
            extent: Some([900.0, 900.0]),
            section: None,
            opening_area: 0.0,
            opening_weight: 0.0,
        })
    ));
    let aid = model.wall_plates.last().unwrap().id;
    assert!(undo.run(
        &mut model,
        Box::new(crate::SetAttachedWallPlateExtent {
            id: aid,
            extent: Some([1200.0, -300.0]),
        })
    ));
    match &model.wall_plates[aid.index()].shape {
        WallPlateShape::Attached { extent, .. } => assert_eq!(*extent, Some([1200.0, -300.0])),
        other => panic!("{other:?}"),
    }
    assert!(
        !undo.run(
            &mut model,
            Box::new(crate::SetAttachedWallPlateExtent {
                id: aid,
                extent: Some([f64::NAN, 0.0]),
            })
        ),
        "非有限の張り出し量は Noop"
    );

    assert!(
        !undo.run(
            &mut model,
            Box::new(crate::SetAttachedWallPlateAnchor {
                id: aid,
                anchor: RegionAnchor::Point(NodeId(0)),
            })
        ),
        "壁の取付き先としては使わない Point は Noop"
    );
    assert!(undo.run(
        &mut model,
        Box::new(crate::SetAttachedWallPlateAnchor {
            id: aid,
            anchor: RegionAnchor::Line {
                nodes: [NodeId(1), NodeId(2)],
                span: [0.0, 1.0],
                transfer: LoadTransfer::Anchor,
            },
        })
    ));
    assert!(model.validate().is_ok(), "{:?}", model.validate());
}

/// 壁版割当領域への割当・版なし・未設定を undo で往復する。
#[test]
fn test_wall_plate_region_assignment_roundtrip() {
    use sepika_core::ids::{NodeId, WallPlateAssignmentRegionId};
    use sepika_core::model::{PlateAssignment, WallPlate, WallPlateShape};

    let mut model = seeded_model(4, 0);
    for n in &mut model.nodes {
        n.coord[2] = 3000.0;
    }
    let boundary = vec![NodeId(0), NodeId(1), NodeId(2), NodeId(3)];
    let first = model.add_enclosed_wall_plate_from_nodes(
        &boundary,
        WallPlate {
            src_wall_detailing_confirmed: false,
            src_steel_plate: None,
            dl_support: None,
            self_weight_shares: Vec::new(),
            id: sepika_core::ids::WallPlateId(0),
            shape: WallPlateShape::Enclosed,
            section: None,
            opening_area: 0.0,
            opening_weight: 0.0,
            openings: vec![],
            loads: vec![],
            slit: Default::default(),
        },
    );
    let region = model
        .wall_plate_assignment_region(first)
        .expect("割当領域")
        .id;
    let mut undo = UndoStack::default();

    assert!(undo.run(&mut model, Box::new(crate::UnsetWallPlateRegion { region })));
    assert!(model.wall_plates.is_empty());
    assert_eq!(
        model.wall_assignment_region(region).unwrap().assignment,
        PlateAssignment::Unset
    );

    assert!(undo.run(
        &mut model,
        Box::new(crate::AssignWallPlateToRegion {
            region,
            section: None,
            opening_area: 0.0,
            opening_weight: 0.0,
        })
    ));
    assert_eq!(model.wall_plates.len(), 1);
    assert!(matches!(
        model.wall_plates[0].shape,
        WallPlateShape::Enclosed
    ));
    assert_eq!(
        model.wall_plates[0].boundary_nodes(&model),
        Some(boundary.clone())
    );
    assert_eq!(
        model.wall_assignment_region(region).unwrap().assignment,
        PlateAssignment::Plate(model.wall_plates[0].id)
    );

    assert!(!undo.run(
        &mut model,
        Box::new(crate::AssignWallPlateToRegion {
            region: WallPlateAssignmentRegionId(99),
            section: None,
            opening_area: 0.0,
            opening_weight: 0.0,
        })
    ));
    assert!(!undo.run(
        &mut model,
        Box::new(crate::AssignWallPlateToRegion {
            region,
            section: None,
            opening_area: 0.0,
            opening_weight: 0.0,
        })
    ));

    assert!(undo.run(
        &mut model,
        Box::new(crate::SetWallPlateRegionNoPlate { region })
    ));
    assert!(model.wall_plates.is_empty());
    undo.undo(&mut model);
    assert_eq!(model.wall_plates.len(), 1);
    assert_eq!(
        model.wall_assignment_region(region).unwrap().assignment,
        PlateAssignment::Plate(model.wall_plates[0].id)
    );
    assert!(model.validate().is_ok(), "{:?}", model.validate());
}

/// 壁版割当領域を「版なし」／未設定に戻す undo で、取り除いた壁版の
/// `WallRegion.wall_plate_ids` の所属も復元する。
#[test]
fn test_unset_wall_plate_region_restores_wall_region_membership() {
    use sepika_core::ids::{NodeId, WallPlateId, WallRegionId};
    use sepika_core::model::{WallPlate, WallPlateShape, WallRegion};

    let mut model = seeded_model(4, 0);
    for n in &mut model.nodes {
        n.coord[2] = 3000.0;
    }
    let plate_id = model.add_enclosed_wall_plate_from_nodes(
        &[NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
        WallPlate {
            src_wall_detailing_confirmed: false,
            src_steel_plate: None,
            dl_support: None,
            self_weight_shares: Vec::new(),
            id: WallPlateId(0),
            shape: WallPlateShape::Enclosed,
            section: None,
            opening_area: 0.0,
            opening_weight: 0.0,
            openings: vec![],
            loads: vec![],
            slit: Default::default(),
        },
    );
    let region = model
        .wall_plate_assignment_region(plate_id)
        .expect("割当領域")
        .id;
    let mut wall_region = WallRegion::new(
        WallRegionId(0),
        vec![NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
    );
    wall_region.wall_plate_ids = vec![plate_id];
    model.wall_regions.push(wall_region);

    let mut undo = UndoStack::default();
    assert!(undo.run(&mut model, Box::new(crate::UnsetWallPlateRegion { region })));
    assert!(model.wall_plates.is_empty());
    assert!(model.wall_regions[0].wall_plate_ids.is_empty());

    undo.undo(&mut model);
    assert_eq!(model.wall_plates.len(), 1);
    assert_eq!(
        model.wall_regions[0].wall_plate_ids,
        vec![plate_id],
        "undo で壁領域の所属も戻る"
    );
}

/// 壁領域に帰属した壁版を削除すると `WallRegion.wall_plate_ids` からも除去され、
/// undo で元の位置へ戻る（`DeleteSlab`/`InsertSlab` の壁版版）。
#[test]
fn test_delete_wall_plate_cascades_region_ids_and_undoes() {
    use sepika_core::ids::{NodeId, WallPlateId, WallRegionId};
    use sepika_core::model::{WallPlate, WallPlateShape, WallRegion};

    let mut model = seeded_model(4, 0);
    for n in &mut model.nodes {
        n.coord[2] = 3000.0;
    }
    model.add_enclosed_wall_plate_from_nodes(
        &[NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
        WallPlate {
            src_wall_detailing_confirmed: false,
            src_steel_plate: None,
            dl_support: None,
            self_weight_shares: Vec::new(),
            id: WallPlateId(0),
            shape: WallPlateShape::Enclosed,
            section: None,
            opening_area: 0.0,
            opening_weight: 0.0,
            openings: vec![],
            loads: vec![],
            slit: Default::default(),
        },
    );
    let mut region = WallRegion::new(
        WallRegionId(0),
        vec![NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
    );
    region.wall_plate_ids = vec![WallPlateId(0)];
    model.wall_regions.push(region);

    let mut undo = UndoStack::default();
    assert!(undo.run(
        &mut model,
        Box::new(crate::DeleteWallPlate { id: WallPlateId(0) })
    ));
    assert!(model.wall_plates.is_empty());
    assert!(model.wall_regions[0].wall_plate_ids.is_empty());
    assert!(model.validate().is_ok(), "{:?}", model.validate());

    undo.undo(&mut model);
    assert_eq!(model.wall_plates.len(), 1);
    assert_eq!(model.wall_regions[0].wall_plate_ids, vec![WallPlateId(0)]);
    assert!(model.validate().is_ok(), "{:?}", model.validate());
}

/// 間柱の端部負担率を安定 ID で設定し、取り消せる。
#[test]
fn 間柱端部負担率を設定し取り消せる() {
    let mut model = Model::default();
    model
        .unassigned_posts
        .push(sepika_core::model::SecondaryMember {
            display_local_axis: None,
            id: sepika_core::ids::SecondaryMemberId(0),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            gravity_end_shares: None,
            kind: sepika_core::model::SecondaryMemberKind::Post,
            ends: sepika_core::model::SecondaryMemberEnds::Detached([
                [0.0, 0.0, 0.0],
                [0.0, 0.0, 3000.0],
            ]),
            section: None,
            name: "P1".into(),
        });
    let cmd = SetPostGravityEndShares {
        member: sepika_core::ids::SecondaryMemberId(0),
        shares: Some([0.25, 0.75]),
    };
    let undo = cmd.apply(&mut model);
    assert_eq!(
        model.unassigned_posts[0].gravity_end_shares,
        Some([0.25, 0.75])
    );
    undo.apply(&mut model);
    assert_eq!(model.unassigned_posts[0].gravity_end_shares, None);
}

#[test]
fn 先端荷重の編集検証と取り消し() {
    use sepika_core::ids::LoadCaseId;
    use sepika_core::model::{LoadTransfer, RegionAnchor, SlabTipLoad, TipLoadDirection};

    let mut model = seeded_model(2, 1);
    model.load_cases = sepika_core::model::default_load_cases();
    crate::AddAttachedSlab {
        anchor: RegionAnchor::Line {
            nodes: [NodeId(0), NodeId(1)],
            span: [0.0, 1.0],
            transfer: LoadTransfer::Anchor,
        },
        extent: [1000.0; 2],
        plate: Default::default(),
    }
    .apply(&mut model);
    let id = SlabId(0);
    let load = SlabTipLoad {
        case: LoadCaseId(3),
        intensity: 2.0,
        direction: TipLoadDirection::NegY,
    };
    let mut undo = UndoStack::default();
    assert!(undo.run(
        &mut model,
        Box::new(crate::SetSlabTipLoads {
            id,
            loads: vec![load.clone()]
        })
    ));
    undo.undo(&mut model);
    assert!(model.slabs[0].tip_loads.is_empty());
    undo.redo(&mut model);
    for invalid in [f64::NAN, f64::INFINITY, -1.0] {
        assert!(!undo.run(
            &mut model,
            Box::new(crate::SetSlabTipLoads {
                id,
                loads: vec![SlabTipLoad {
                    intensity: invalid,
                    ..load.clone()
                }],
            })
        ));
        assert_eq!(model.slabs[0].tip_loads, vec![load.clone()]);
    }
    assert!(!undo.run(
        &mut model,
        Box::new(crate::SetSlabTipLoads {
            id,
            loads: vec![SlabTipLoad {
                case: LoadCaseId(999),
                ..load.clone()
            }],
        })
    ));
    assert!(!undo.run(
        &mut model,
        Box::new(crate::SetAttachedAnchor {
            id,
            anchor: RegionAnchor::Point(NodeId(0)),
        })
    ));
    assert!(model.validate().is_ok(), "{:?}", model.validate());
    model.slabs[0].tip_loads[0].intensity = -1.0;
    assert!(model.validate().is_err());
    model.slabs[0].tip_loads[0] = load;
    model.slabs[0].shape = sepika_core::model::SlabShape::Enclosed;
    assert!(model.validate().is_err());
}

#[test]
fn 荷重ケース削除は先端荷重参照を取り消し可能な形で更新する() {
    use sepika_core::ids::LoadCaseId;
    use sepika_core::model::{LoadTransfer, RegionAnchor, SlabTipLoad, TipLoadDirection};

    let mut model = seeded_model(2, 1);
    model.load_cases = sepika_core::model::default_load_cases();
    model.combinations.clear();
    crate::AddAttachedSlab {
        anchor: RegionAnchor::Line {
            nodes: [NodeId(0), NodeId(1)],
            span: [0.0, 1.0],
            transfer: LoadTransfer::Anchor,
        },
        extent: [1000.0; 2],
        plate: Default::default(),
    }
    .apply(&mut model);
    model.slabs[0].tip_loads = vec![
        SlabTipLoad {
            case: LoadCaseId(2),
            intensity: 1.0,
            direction: TipLoadDirection::NegX,
        },
        SlabTipLoad {
            case: LoadCaseId(4),
            intensity: 2.0,
            direction: TipLoadDirection::NegZ,
        },
    ];
    let mut undo = UndoStack::default();
    assert!(undo.run(
        &mut model,
        Box::new(crate::DeleteLoadCase { id: LoadCaseId(2) })
    ));
    assert_eq!(model.slabs[0].tip_loads.len(), 1);
    assert_eq!(model.slabs[0].tip_loads[0].case, LoadCaseId(3));
    undo.undo(&mut model);
    assert_eq!(model.slabs[0].tip_loads.len(), 2);
    assert_eq!(model.slabs[0].tip_loads[1].case, LoadCaseId(4));
    undo.redo(&mut model);
    assert_eq!(model.slabs[0].tip_loads[0].case, LoadCaseId(3));
}

#[test]
fn attached_slab_rejection_preserves_model_and_undo_redo_history() {
    use sepika_core::model::{LoadTransfer, RegionAnchor};
    let mut model = Model::default();
    for (i, x) in [0.0, 4000.0].into_iter().enumerate() {
        model.nodes.push(Node {
            id: NodeId(i as u32),
            coord: [x, 0.0, 0.0],
            restraint: Dof6Mask::FREE,
            mass: None,
            story: None,
            support_spring: None,
        });
    }
    model.elements.push(ElementData {
        id: ElemId(0),
        kind: ElementKind::Beam,
        nodes: smallvec![NodeId(0), NodeId(1)],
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
    });
    let mut undo = UndoStack::new();
    assert!(undo.run(
        &mut model,
        Box::new(AddAttachedSlab {
            anchor: RegionAnchor::Line {
                nodes: [NodeId(0), NodeId(1)],
                span: [0.25, 0.75],
                transfer: LoadTransfer::Anchor
            },
            extent: [1000.0, 2000.0],
            plate: SlabPlate::default()
        })
    ));
    assert!(undo.run(
        &mut model,
        Box::new(SetAttachedExtent {
            id: SlabId(0),
            extent: [2000.0, 2000.0]
        })
    ));
    undo.undo(&mut model);
    let original = model.clone();
    let revision = undo.revision();
    let undo_label = undo.undo_label().unwrap().to_owned();
    let redo_label = undo.redo_label().unwrap().to_owned();
    let mut slab = model.slabs[0].clone();
    let error = {
        slab.shape = SlabShape::Attached {
            anchor: RegionAnchor::Line {
                nodes: [NodeId(0), NodeId(1)],
                span: [0.25, 0.75],
                transfer: LoadTransfer::Anchor,
            },
            extent: [1000.0, -1000.0],
        };
        model.validate_attached_slab(&slab).unwrap_err().to_string()
    };
    assert!(!undo.run(
        &mut model,
        Box::new(SetAttachedExtent {
            id: SlabId(0),
            extent: [1000.0, -1000.0]
        })
    ));
    assert_eq!(undo.last_error(), Some(error.as_str()));
    assert_eq!(format!("{model:?}"), format!("{original:?}"));
    assert_eq!(undo.revision(), revision);
    assert_eq!(undo.undo_label(), Some(undo_label.as_str()));
    assert_eq!(undo.redo_label(), Some(redo_label.as_str()));
    assert!(!undo.run(
        &mut model,
        Box::new(CompositeCommand {
            label: "無効な複合".into(),
            children: vec![
                Box::new(SetAttachedExtent {
                    id: SlabId(0),
                    extent: [1500.0; 2]
                }),
                Box::new(SetNodeCoord {
                    node: NodeId(1),
                    coord: [0.0, 0.0, 0.0]
                })
            ]
        })
    ));
    assert_eq!(format!("{model:?}"), format!("{original:?}"));
    assert_eq!(undo.revision(), revision);
    assert!(undo.can_redo());
}

mod member_load_coordinate_contract {
    use super::*;
    use sepika_core::model::{
        LoadCase, LoadCaseKind, LoadSource, MemberLoad, MemberLoadExtent, MemberLoadKind,
    };

    fn model() -> Model {
        let mut model = seeded_model(4, 2);
        model.nodes[1].coord = [6000.0, 0.0, 0.0];
        model.nodes[2].coord = [0.0, 5000.0, 0.0];
        model.nodes[3].coord = [6000.0, 5000.0, 0.0];
        model.elements[1].nodes = smallvec![NodeId(2), NodeId(3)];
        let mut full = MemberLoad::full_length_uniform(ElemId(0), [0.0, 0.0, -1.0], 6000.0, 10.0);
        full.name = "機器".into();
        let fixed = MemberLoad::manual(
            ElemId(0),
            [0.0, 0.0, -1.0],
            MemberLoadKind::Distributed {
                a: 1000.0,
                b: 3000.0,
                w1: 10.0,
                w2: 10.0,
            },
        );
        let other = MemberLoad::full_length_uniform(ElemId(1), [0.0, 0.0, -1.0], 6000.0, 20.0);
        let auto = MemberLoad::auto(
            ElemId(0),
            [0.0, 0.0, -1.0],
            MemberLoadKind::Distributed {
                a: 0.0,
                b: 6000.0,
                w1: 2.0,
                w2: 2.0,
            },
        );
        let tip = MemberLoad {
            source: LoadSource::SlabTip,
            ..auto.clone()
        };
        model.load_cases.push(LoadCase {
            origin: Default::default(),
            id: LoadCaseId(0),
            name: "追加".into(),
            kind: LoadCaseKind::Other,
            nodal: vec![],
            member: vec![full, fixed, other, auto, tip],
        });
        model
    }

    #[test]
    fn extension_keeps_intensity_identity_direction_and_undoes_as_one_edit() {
        let mut model = model();
        let before = model.clone();
        let mut undo = UndoStack::new();
        assert!(undo.run(
            &mut model,
            Box::new(SetNodeCoord {
                node: NodeId(1),
                coord: [8000.0, 0.0, 0.0]
            })
        ));
        let load = &model.load_cases[0].member[0];
        assert_eq!(
            load.kind,
            MemberLoadKind::Distributed {
                a: 0.0,
                b: 8000.0,
                w1: 10.0,
                w2: 10.0
            }
        );
        assert_eq!(load.extent, MemberLoadExtent::FullLengthUniform);
        assert_eq!(
            (load.elem, load.name.as_str(), load.dir),
            (ElemId(0), "機器", [0.0, 0.0, -1.0])
        );
        assert_eq!(
            &model.load_cases[0].member[1..],
            &before.load_cases[0].member[1..]
        );
        let after = model.clone();
        undo.undo(&mut model);
        assert_eq!(format!("{model:?}"), format!("{before:?}"));
        undo.redo(&mut model);
        assert_eq!(format!("{model:?}"), format!("{after:?}"));
    }

    #[test]
    fn invalid_shortening_and_zero_length_preserve_model_and_history() {
        for coord in [[2000.0, 0.0, 0.0], [0.0, 0.0, 0.0]] {
            let mut model = model();
            let before = model.clone();
            let mut undo = UndoStack::new();
            assert!(!undo.run(
                &mut model,
                Box::new(SetNodeCoord {
                    node: NodeId(1),
                    coord
                })
            ));
            assert_eq!(format!("{model:?}"), format!("{before:?}"));
            assert_eq!(undo.revision(), 0);
            assert!(!undo.can_undo());
            let reason = undo.last_error().unwrap();
            assert!(reason.contains("荷重ケース 0 (追加)"));
            assert!(reason.contains("member[") && reason.contains("部材 0"));
            assert!(
                reason.contains(if coord == [0.0, 0.0, 0.0] {
                    "全長追従の材長が非正または非有限"
                } else {
                    "分布区間 [1000, 3000] mm"
                }),
                "{reason}"
            );
            let inverse = SetNodeCoord {
                node: NodeId(1),
                coord,
            }
            .apply(&mut model);
            assert!(inverse.rejection().is_some());
            assert_eq!(format!("{model:?}"), format!("{before:?}"));
        }
    }

    #[test]
    fn translation_validates_final_coordinates_even_when_intermediate_member_is_zero_length() {
        let mut model = model();
        let before = model.clone();
        let mut undo = UndoStack::new();
        assert!(undo.run(
            &mut model,
            Box::new(CompositeCommand {
                label: "平行移動".into(),
                children: vec![
                    Box::new(CompositeCommand {
                        label: "内側".into(),
                        children: vec![Box::new(SetNodeCoord {
                            node: NodeId(0),
                            coord: [6000.0, 0.0, 0.0]
                        })]
                    }),
                    Box::new(SetNodeCoord {
                        node: NodeId(1),
                        coord: [12000.0, 0.0, 0.0]
                    }),
                ]
            })
        ));
        assert_eq!(model.load_cases, before.load_cases);
        assert_eq!(model.nodes[0].coord, [6000.0, 0.0, 0.0]);
        let after = model.clone();
        undo.undo(&mut model);
        assert_eq!(format!("{model:?}"), format!("{before:?}"));
        undo.redo(&mut model);
        assert_eq!(format!("{model:?}"), format!("{after:?}"));
    }

    #[test]
    fn rotation_keeps_global_direction_and_fixed_load_positions() {
        let mut model = model();
        let before = model.clone();
        assert!(UndoStack::new().run(
            &mut model,
            Box::new(SetNodeCoord {
                node: NodeId(1),
                coord: [0.0, 6000.0, 0.0]
            })
        ));
        assert_eq!(model.load_cases, before.load_cases);
    }

    #[test]
    fn invalid_composite_final_candidate_is_rejected_as_a_whole() {
        let mut model = model();
        let before = model.clone();
        let mut undo = UndoStack::new();
        assert!(!undo.run(
            &mut model,
            Box::new(CompositeCommand {
                label: "不正短縮".into(),
                children: vec![
                    Box::new(SetNodeCoord {
                        node: NodeId(0),
                        coord: [6000.0, 0.0, 0.0]
                    }),
                    Box::new(SetNodeCoord {
                        node: NodeId(1),
                        coord: [8000.0, 0.0, 0.0]
                    }),
                ]
            })
        ));
        assert_eq!(format!("{model:?}"), format!("{before:?}"));
        assert_eq!(undo.revision(), 0);
        assert!(undo.last_error().unwrap().contains("member[1]"));
    }

    #[test]
    fn equal_intensity_fixed_full_span_and_point_are_not_inferred_as_following() {
        let mut model = model();
        model.load_cases[0].member = vec![
            MemberLoad::manual(
                ElemId(0),
                [0.0, 0.0, -1.0],
                MemberLoadKind::Distributed {
                    a: 0.0,
                    b: 6000.0,
                    w1: 10.0,
                    w2: 10.0,
                },
            ),
            MemberLoad::manual(
                ElemId(0),
                [0.0, 0.0, -1.0],
                MemberLoadKind::Point { a: 5000.0, p: 20.0 },
            ),
        ];
        let loads = model.load_cases.clone();
        let mut undo = UndoStack::new();
        assert!(undo.run(
            &mut model,
            Box::new(SetNodeCoord {
                node: NodeId(1),
                coord: [8000.0, 0.0, 0.0]
            })
        ));
        assert_eq!(model.load_cases, loads);
        let before = model.clone();
        assert!(!undo.run(
            &mut model,
            Box::new(SetNodeCoord {
                node: NodeId(1),
                coord: [4000.0, 0.0, 0.0]
            })
        ));
        assert_eq!(format!("{model:?}"), format!("{before:?}"));
    }
    #[test]
    fn every_loaded_member_sharing_the_edited_node_follows_without_touching_fixed_loads() {
        let mut model = model();
        model.elements[1].nodes = smallvec![NodeId(1), NodeId(3)];
        model.load_cases[0].member[2] =
            MemberLoad::full_length_uniform(ElemId(1), [0.0, 0.0, -1.0], 5000.0, 20.0);
        let before = model.load_cases[0].member.clone();
        assert!(UndoStack::new().run(
            &mut model,
            Box::new(SetNodeCoord {
                node: NodeId(1),
                coord: [6000.0, -3000.0, 0.0]
            })
        ));
        assert_eq!(
            model.load_cases[0].member[2].kind,
            MemberLoadKind::Distributed {
                a: 0.0,
                b: 8000.0,
                w1: 20.0,
                w2: 20.0
            }
        );
        assert_eq!(model.load_cases[0].member[1], before[1]);
        assert_eq!(model.load_cases[0].member[3..], before[3..]);
    }

    #[test]
    fn point_and_trapezoid_positions_are_preserved_and_invalid_shortening_has_identity() {
        for kind in [
            MemberLoadKind::Point { a: 5000.0, p: 20.0 },
            MemberLoadKind::Distributed {
                a: 1000.0,
                b: 5000.0,
                w1: 2.0,
                w2: 10.0,
            },
        ] {
            let mut model = model();
            model.load_cases[0].member = vec![MemberLoad::manual(
                ElemId(0),
                [0.0, 0.0, -1.0],
                kind.clone(),
            )];
            let mut undo = UndoStack::new();
            assert!(undo.run(
                &mut model,
                Box::new(SetNodeCoord {
                    node: NodeId(1),
                    coord: [8000.0, 0.0, 0.0]
                })
            ));
            assert_eq!(model.load_cases[0].member[0].kind, kind);
            let before = format!("{model:?}");
            assert!(!undo.run(
                &mut model,
                Box::new(SetNodeCoord {
                    node: NodeId(1),
                    coord: [4000.0, 0.0, 0.0]
                })
            ));
            assert_eq!(format!("{model:?}"), before);
            assert!(undo.last_error().unwrap().contains("member[0]"));
        }
    }
}

#[test]
fn id変更情報は受理した複合操作の順序だけを表す() {
    let mut model = Model {
        sections: (0..4).map(|id| bare_section(SectionId(id), None)).collect(),
        ..Default::default()
    };
    let mut undo = UndoStack::new();
    assert!(undo.run(
        &mut model,
        Box::new(CompositeCommand {
            label: "複数断面削除".into(),
            children: vec![
                Box::new(DeleteSection { id: SectionId(2) }),
                Box::new(Noop),
                Box::new(CompositeCommand {
                    label: "下位断面削除".into(),
                    children: vec![
                        Box::new(DeleteSection { id: SectionId(0) }),
                        Box::new(DeleteSection { id: SectionId(99) }),
                    ],
                }),
            ],
        })
    ));
    assert_eq!(
        undo.id_changes(),
        &[
            IdChange::SectionRemoved(SectionId(2)),
            IdChange::SectionRemoved(SectionId(0)),
        ]
    );
    assert_eq!(
        model
            .sections
            .iter()
            .map(|section| section.name.as_str())
            .collect::<Vec<_>>(),
        ["S1", "S3"]
    );
    undo.undo(&mut model);
    assert_eq!(
        undo.id_changes(),
        &[
            IdChange::SectionInserted(SectionId(0)),
            IdChange::SectionInserted(SectionId(2)),
        ]
    );
    undo.redo(&mut model);
    assert_eq!(
        undo.id_changes(),
        &[
            IdChange::SectionRemoved(SectionId(2)),
            IdChange::SectionRemoved(SectionId(0)),
        ]
    );
    assert!(!undo.run(
        &mut model,
        Box::new(CompositeCommand {
            label: "全件変更なし".into(),
            children: vec![
                Box::new(Noop),
                Box::new(DeleteSection { id: SectionId(99) })
            ],
        })
    ));
    assert!(undo.id_changes().is_empty());
}

#[test]
fn 複合編集全体を拒否した場合はid変更も履歴も確定しない() {
    struct Reject;
    impl EditCommand for Reject {
        fn apply(&self, _model: &mut Model) -> Box<dyn EditCommand> {
            Box::new(RejectedEdit("拒否".into()))
        }
        fn label(&self) -> &str {
            "拒否される編集"
        }
    }
    let mut model = Model {
        sections: (0..3).map(|id| bare_section(SectionId(id), None)).collect(),
        ..Default::default()
    };
    let mut undo = UndoStack::new();
    assert!(undo.run(&mut model, Box::new(DeleteSection { id: SectionId(2) })));
    undo.undo(&mut model);
    let revision = undo.revision();
    assert!(!undo.run(
        &mut model,
        Box::new(CompositeCommand {
            label: "拒否される複合操作".into(),
            children: vec![
                Box::new(DeleteSection { id: SectionId(0) }),
                Box::new(Reject),
            ],
        })
    ));
    assert!(undo.id_changes().is_empty());
    assert_eq!(undo.revision(), revision);
    assert!(undo.can_redo());
    assert_eq!(
        model
            .sections
            .iter()
            .map(|section| section.name.as_str())
            .collect::<Vec<_>>(),
        ["S0", "S1", "S2"]
    );
}

#[test]
fn rc_reference_selection_undo_redo_preserves_hysteresis() {
    use sepika_core::model::{HysteresisModel, RcBeamReference};
    let mut model = seeded_model(2, 1);
    model.set_member_hysteresis(ElemId(0), HysteresisModel::Takeda);
    let mut stack = UndoStack::new();
    stack.run(
        &mut model,
        Box::new(SetMemberRcBeamReference {
            elem: ElemId(0),
            reference: Some(RcBeamReference::AntisymmetricHalfMemberWithoutAxialForce),
        }),
    );
    assert_eq!(
        model.member_rc_beam_reference(ElemId(0)),
        Some(RcBeamReference::AntisymmetricHalfMemberWithoutAxialForce)
    );
    stack.undo(&mut model);
    assert_eq!(model.member_rc_beam_reference(ElemId(0)), None);
    assert_eq!(
        model.member_hysteresis(ElemId(0)),
        Some(HysteresisModel::Takeda)
    );
    stack.redo(&mut model);
    assert_eq!(
        model.member_rc_beam_reference(ElemId(0)),
        Some(RcBeamReference::AntisymmetricHalfMemberWithoutAxialForce)
    );
    let inverse = SetMemberRcBeamReference {
        elem: ElemId(99),
        reference: Some(RcBeamReference::AntisymmetricHalfMemberWithoutAxialForce),
    }
    .apply(&mut model);
    assert!(inverse.is_noop());
    assert_eq!(model.member_rc_beam_reference(ElemId(99)), None);
}

#[test]
fn supplied_rc_depth_edit_preserves_shape_geometry_and_other_properties() {
    use sepika_core::model::PropertyBasis;
    use sepika_core::section_shape::{BeamStirrup, RcBeamRebar, SectionShape};
    let shape = SectionShape::RcBeamRect {
        b: 300.0,
        d: 600.0,
        rebar: RcBeamRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(25.0),
            top: vec![3],
            bottom: vec![3],
            cover: 40.0,
            stirrup: BeamStirrup {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs: 2,
            },
        },
    };
    let mut original = shape.to_section(SectionId(0), "RC幾何".into());
    original.frame_use = Some(sepika_core::model::FrameSectionUse::Girder);
    let mut model = Model::default();
    model.sections.push(original.clone());
    let mut stack = UndoStack::new();
    assert!(stack.run(
        &mut model,
        Box::new(SetSectionField {
            id: SectionId(0),
            field: SectionField::Depth,
            value: 1200.0,
        })
    ));
    let changed = &model.sections[0];
    assert_eq!(changed.depth, 1200.0);
    assert_eq!(changed.property_basis.depth, PropertyBasis::Supplied);
    assert_eq!(changed.shape, Some(shape));
    assert_eq!(changed.iy, original.iy);
    assert_eq!(changed.iz, original.iz);
    assert_eq!(changed.width, original.width);
    stack.undo(&mut model);
    assert_eq!(model.sections[0], original);
}

#[test]
fn secondary_cft_assignment_placement_and_shape_changes_leave_model_and_undo_unchanged() {
    use sepika_core::model::{
        FrameSectionUse, SecondaryMemberAnchor, SecondaryMemberEnds, SecondaryMemberKind,
        SupportMemberId, WallRegion,
    };
    use sepika_core::section_shape::SectionShape;
    for (shape, allowed_shape) in [
        (
            SectionShape::CftBox {
                height: 400.0,
                width: 400.0,
                thick: 10.0,
                horizontal_thick: 10.0,
                corner_r: Some(0.0),
            },
            SectionShape::SteelBox {
                height: 400.0,
                width: 400.0,
                thick: 10.0,
                horizontal_thick: 10.0,
                corner_r: Some(0.0),
            },
        ),
        (
            SectionShape::CftPipe {
                outer_dia: 400.0,
                thick: 10.0,
            },
            SectionShape::SteelPipe {
                outer_dia: 400.0,
                thick: 10.0,
            },
        ),
    ] {
        for kind in [SecondaryMemberKind::Beam, SecondaryMemberKind::Post] {
            for assigned in [false, true] {
                let mut model = seeded_model(4, 1);
                model.sections.push(bare_section(SectionId(0), None));
                model.sections[0].frame_use = Some(kind.section_use());
                let mut section = shape.clone().to_section(SectionId(1), "CFT".into());
                section.frame_use = Some(FrameSectionUse::Column);
                model.sections.push(section);
                let mut sm = make_sm(0, kind);
                let ends = SecondaryMemberEnds::Supported([
                    SecondaryMemberAnchor {
                        support: SupportMemberId::Primary(ElemId(0)),
                        position: 0.0,
                    },
                    SecondaryMemberAnchor {
                        support: SupportMemberId::Primary(ElemId(0)),
                        position: 1.0,
                    },
                ]);
                sm.ends = ends;
                sm.section = Some(SectionId(0));
                match (kind, assigned) {
                    (SecondaryMemberKind::Beam, false) => model.unassigned_beams.push(sm),
                    (SecondaryMemberKind::Post, false) => model.unassigned_posts.push(sm),
                    (SecondaryMemberKind::Beam, true) => {
                        let mut r = FloorRegion::new(FloorRegionId(0), vec![]);
                        r.secondary_beams.push(sm);
                        model.floor_regions.push(r);
                    }
                    (SecondaryMemberKind::Post, true) => {
                        let mut r = WallRegion::new(WallRegionId(0), vec![]);
                        r.posts.push(sm);
                        model.wall_regions.push(r);
                    }
                }
                assert!(model.validate().is_ok(), "{:?}", model.validate());
                for cft in [false, true] {
                    let mut model = model.clone();
                    if !cft {
                        model.sections[1].shape = None;
                        model.sections[1].frame_use = Some(kind.section_use());
                    }
                    let before = model;
                    let mut commands: Vec<Box<dyn EditCommand>> = vec![
                        Box::new(EditSectionShape {
                            section: SectionId(0),
                            new_shape: if cft {
                                shape.clone()
                            } else {
                                allowed_shape.clone()
                            },
                            frame_use: Some(if cft {
                                FrameSectionUse::Column
                            } else {
                                kind.section_use()
                            }),
                        }),
                        Box::new(PlaceSecondaryMember {
                            parent: SecondaryParent::Unassigned,
                            kind,
                            ends,
                            section: Some(SectionId(1)),
                            name: "禁止二次CFT".into(),
                        }),
                    ];
                    if assigned {
                        commands.push(match kind {
                            SecondaryMemberKind::Beam => Box::new(SetFloorRegionBeamSection {
                                region: FloorRegionId(0),
                                index: 0,
                                section: Some(SectionId(1)),
                            }),
                            SecondaryMemberKind::Post => Box::new(SetWallRegionPostSection {
                                region: WallRegionId(0),
                                index: 0,
                                section: Some(SectionId(1)),
                            }),
                        });
                    } else {
                        let candidate = sepika_core::model::SecondaryMember {
                            section: Some(SectionId(1)),
                            ends,
                            ..make_sm(1, kind)
                        };
                        commands.push(match kind {
                            SecondaryMemberKind::Beam => {
                                Box::new(AddUnassignedBeam { sm: candidate })
                            }
                            SecondaryMemberKind::Post => {
                                Box::new(AddUnassignedPost { sm: candidate })
                            }
                        });
                    }
                    for command in commands {
                        let mut actual = before.clone();
                        let mut stack = UndoStack::new();
                        let label = command.label().to_owned();
                        assert_eq!(
                            stack.run(&mut actual, command),
                            !cft,
                            "{label}: {kind:?}, assigned={assigned}, cft={cft}"
                        );
                        if cft {
                            assert!(actual.eq_ignoring_dofmap(&before));
                            assert_eq!(stack.revision(), 0);
                            assert!(!stack.can_undo());
                        } else {
                            stack.undo(&mut actual);
                            assert!(actual.eq_ignoring_dofmap(&before));
                        }
                    }
                }
            }
        }
    }
}

mod fixed_distance_input_contract {
    use super::*;
    use sepika_core::model::{LoadCase, LoadCaseKind, MemberLoad, MemberLoadKind};

    fn model() -> Model {
        let mut model = seeded_model(2, 1);
        model.nodes[1].coord = [6000.0, 0.0, 0.0];
        model.load_cases = vec![LoadCase {
            origin: Default::default(),
            id: LoadCaseId(0),
            name: "635対照".into(),
            kind: LoadCaseKind::Other,
            nodal: vec![],
            member: vec![],
        }];
        model
    }

    #[test]
    fn issue635_add_set_and_model_validation_share_strict_position_bounds() {
        let points = [
            -1.0,
            0.0,
            3000.0,
            6000.0,
            6000.5,
            6001.5,
            7000.0,
            f64::NAN,
            f64::INFINITY,
        ];
        let point_expected = [false, true, true, true, false, false, false, false, false];
        let intervals = [
            (-2000.0, -1000.0),
            (-1000.0, 1000.0),
            (5000.0, 7000.0),
            (7000.0, 8000.0),
            (0.0, 6000.0),
            (1000.0, 3000.0),
            (1000.0, 1000.0),
            (3000.0, 1000.0),
            (1000.0, 1000.0 + 1e-10),
            (0.0, 6000.5),
            (0.0, 6001.5),
            (f64::NAN, 3000.0),
            (0.0, f64::INFINITY),
        ];
        let interval_expected = [
            false, false, false, false, true, true, false, false, true, false, false, false, false,
        ];
        let kinds = points
            .into_iter()
            .zip(point_expected)
            .map(|(a, ok)| (MemberLoadKind::Point { a, p: 0.0 }, ok))
            .chain(
                intervals
                    .into_iter()
                    .zip(interval_expected)
                    .map(|((a, b), ok)| {
                        (
                            MemberLoadKind::Distributed {
                                a,
                                b,
                                w1: 1.0,
                                w2: -1.0,
                            },
                            ok,
                        )
                    }),
            );
        for (kind, expected) in kinds {
            let load = MemberLoad::manual(ElemId(0), [0.0, 0.0, -1.0], kind);
            assert_eq!(
                load.validate_extent(6000.0).is_ok(),
                expected,
                "{:?}",
                load.kind
            );
            let mut raw = model();
            raw.load_cases[0].member.push(load.clone());
            assert_eq!(raw.validate().is_ok(), expected, "{:?}", load.kind);
            if !expected {
                let reason = raw.validate_member_load_extents().unwrap_err();
                assert!(
                    reason.contains("荷重ケース 0 (635対照) member[0] 部材 0"),
                    "{reason}"
                );
                assert!(reason.contains("mm"), "{reason}");
            }
            let mut model = model();
            let mut undo = UndoStack::new();
            let valid = MemberLoad::manual(
                ElemId(0),
                [0.0, 0.0, -1.0],
                MemberLoadKind::Point { a: 3000.0, p: 1.0 },
            );
            assert!(undo.run(
                &mut model,
                Box::new(AddMemberLoad {
                    lc: LoadCaseId(0),
                    load: valid
                })
            ));
            undo.undo(&mut model);
            let before = format!("{model:?}");
            let revision = undo.revision();
            assert_eq!(
                undo.run(
                    &mut model,
                    Box::new(AddMemberLoad {
                        lc: LoadCaseId(0),
                        load: load.clone()
                    })
                ),
                expected
            );
            if !expected {
                assert_eq!(format!("{model:?}"), before);
                assert_eq!(undo.revision(), revision);
                assert!(undo.can_redo());
                assert!(!undo.can_undo());
                let reason = undo.last_error().unwrap();
                assert!(
                    reason.contains("member[0] 部材 0") && reason.contains("mm"),
                    "{reason}"
                );
                undo.redo(&mut model);
            }
            let before = format!("{model:?}");
            let revision = undo.revision();
            assert_eq!(
                undo.run(
                    &mut model,
                    Box::new(SetMemberLoad {
                        lc: LoadCaseId(0),
                        index: 0,
                        load
                    })
                ),
                expected
            );
            if !expected {
                assert_eq!(format!("{model:?}"), before);
                assert_eq!(undo.revision(), revision);
            }
        }
    }

    #[test]
    fn issue635_single_and_composite_shortening_reject_half_millimetre_overrun() {
        for overshoot_mm in [0.5, 1.5] {
            for composite in [false, true] {
                let mut model = model();
                model.load_cases[0].member.push(MemberLoad::manual(
                    ElemId(0),
                    [0.0, 0.0, -1.0],
                    MemberLoadKind::Point { a: 6000.0, p: 1.0 },
                ));
                let command: Box<dyn EditCommand> = if composite {
                    Box::new(CompositeCommand {
                        label: "短縮".into(),
                        children: vec![
                            Box::new(SetNodeCoord {
                                node: NodeId(0),
                                coord: [1000.0, 0.0, 0.0],
                            }),
                            Box::new(SetNodeCoord {
                                node: NodeId(1),
                                coord: [7000.0 - overshoot_mm, 0.0, 0.0],
                            }),
                        ],
                    })
                } else {
                    Box::new(SetNodeCoord {
                        node: NodeId(1),
                        coord: [6000.0 - overshoot_mm, 0.0, 0.0],
                    })
                };
                let before = format!("{model:?}");
                let mut undo = UndoStack::new();
                assert!(!undo.run(&mut model, command));
                assert_eq!(format!("{model:?}"), before);
                assert_eq!(undo.revision(), 0);
                assert!(undo.last_error().unwrap().contains("member[0] 部材 0"));
            }
        }
    }
}

#[test]
fn issue635_copy_to_6000mm_keeps_exact_endpoints_and_skips_point_and_interval_overruns() {
    use sepika_core::frame_gen::{frame_model, FrameSpec};
    use sepika_core::ids::StoryId;
    use sepika_core::model::{MemberLoad, MemberLoadKind};
    let mut model = frame_model(&FrameSpec {
        story_heights: vec![7000.0, 6000.0],
        sl_offsets_mm: vec![Some(0.0); 3],
        ..Default::default()
    })
    .unwrap();
    assign_node_stories(&mut model);
    let column = |story| {
        model
            .elements
            .iter()
            .find(|e| {
                model.member_story(e) == Some(story)
                    && e.nodes.len() == 2
                    && model.nodes[e.nodes[0].index()].coord[0] == 0.0
                    && model.nodes[e.nodes[0].index()].coord[1] == 0.0
                    && model.nodes[e.nodes[1].index()].coord[0] == 0.0
                    && model.nodes[e.nodes[1].index()].coord[1] == 0.0
            })
            .unwrap()
            .id
    };
    let source = column(StoryId(1));
    let target = column(StoryId(2));
    assert_eq!(model.member_length(model.element(source).unwrap()), 7000.0);
    assert_eq!(model.member_length(model.element(target).unwrap()), 6000.0);
    for endpoint_mm in [6000.0, 6000.5, 6001.5] {
        for kind in [
            MemberLoadKind::Point {
                a: endpoint_mm,
                p: 0.0,
            },
            MemberLoadKind::Distributed {
                a: 0.0,
                b: endpoint_mm,
                w1: 1.0,
                w2: -1.0,
            },
        ] {
            model.load_cases[0]
                .member
                .push(MemberLoad::manual(source, [1.0, 0.0, 0.0], kind));
        }
    }
    assert!(model.validate().is_ok());
    let before = model.clone();
    let cmd = CopyStory {
        from: StoryId(1),
        to: vec![StoryId(2)],
        targets: CopyTargets {
            loads: true,
            ..Default::default()
        },
        overwrite: true,
    };
    let report = cmd.preview(&model);
    assert_eq!(report.loads_copied, 2);
    assert_eq!(report.loads_unfit, 4);
    assert!(report
        .summary()
        .contains("材長に収まらず配れなかった荷重 4 件"));
    assert!(model.eq_ignoring_dofmap(&before));
    let mut undo = UndoStack::new();
    assert!(undo.run(&mut model, Box::new(cmd)));
    let copied: Vec<_> = model.load_cases[0]
        .member
        .iter()
        .filter(|l| l.elem == target)
        .collect();
    assert_eq!(copied.len(), 2);
    assert!(copied
        .iter()
        .any(|l| matches!(l.kind, MemberLoadKind::Point { a: 6000.0, p: 0.0 })));
    assert!(copied.iter().any(|l| matches!(
        l.kind,
        MemberLoadKind::Distributed {
            a: 0.0,
            b: 6000.0,
            w1: 1.0,
            w2: -1.0
        }
    )));
    let after = model.clone();
    undo.undo(&mut model);
    assert!(model.eq_ignoring_dofmap(&before));
    undo.redo(&mut model);
    assert!(model.eq_ignoring_dofmap(&after));
}

#[test]
fn issue546_material_commands_reject_nonfinite_and_preserve_history() {
    let mut model = Model::default();
    let mut undo = UndoStack::new();
    assert!(undo.run(
        &mut model,
        Box::new(AddMaterial {
            name: "finite".into(),
            category: MaterialCategory::Steel,
            young: 205000.0,
            poisson: 0.3,
            density: 7.85e-9,
            fc: None,
            fy: Some(235.0),
            strength_factor: None,
            concrete_class: Default::default()
        })
    ));
    assert!(undo.run(
        &mut model,
        Box::new(SetMaterialField {
            id: MaterialId(0),
            field: MaterialField::Young,
            value: Some(204000.0)
        })
    ));
    undo.undo(&mut model);
    let before = model.clone();
    let revision = undo.revision();
    for field in [
        MaterialField::Young,
        MaterialField::Poisson,
        MaterialField::Density,
        MaterialField::Fc,
        MaterialField::Fy,
        MaterialField::StrengthFactor,
    ] {
        for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert!(!undo.run(
                &mut model,
                Box::new(SetMaterialField {
                    id: MaterialId(0),
                    field,
                    value: Some(value)
                })
            ));
            assert!(undo.last_error().unwrap().contains("非有限"));
            assert!(model.eq_ignoring_dofmap(&before));
            assert_eq!(undo.revision(), revision);
            assert!(undo.can_redo());
        }
    }
    for field in [
        MaterialField::Young,
        MaterialField::Poisson,
        MaterialField::Density,
    ] {
        assert!(!undo.run(
            &mut model,
            Box::new(SetMaterialField {
                id: MaterialId(0),
                field,
                value: None
            })
        ));
        assert!(undo.last_error().unwrap().contains("必須空欄"));
    }
    assert!(!undo.run(
        &mut model,
        Box::new(SetMaterialField {
            id: MaterialId(0),
            field: MaterialField::Young,
            value: Some(205000.0)
        })
    ));
    assert!(undo.last_error().is_none());
    assert_eq!(undo.revision(), revision);
    assert!(undo.can_redo());
    assert!(!undo.run(
        &mut model,
        Box::new(AddMaterial {
            name: "bad last field".into(),
            category: MaterialCategory::Steel,
            young: 205000.0,
            poisson: 0.3,
            density: 7.85e-9,
            fc: None,
            fy: None,
            strength_factor: Some(f64::INFINITY),
            concrete_class: Default::default()
        })
    ));
    assert!(model.eq_ignoring_dofmap(&before));
    assert_eq!(undo.revision(), revision);
    assert!(undo.can_redo());
    undo.redo(&mut model);
    assert_eq!(model.materials[0].young, 204000.0);
}

#[test]
fn issue546_signed_zero_is_a_material_change_but_same_bits_are_noop() {
    fn bits(model: &Model, field: MaterialField) -> u64 {
        let m = &model.materials[0];
        match field {
            MaterialField::Young => m.young,
            MaterialField::Poisson => m.poisson,
            MaterialField::Density => m.density,
            MaterialField::Fc => m.fc.unwrap(),
            MaterialField::Fy => m.fy.unwrap(),
            MaterialField::StrengthFactor => m.strength_factor.unwrap(),
        }
        .to_bits()
    }
    let mut model = Model::default();
    let mut undo = UndoStack::new();
    assert!(undo.run(
        &mut model,
        Box::new(AddMaterial {
            name: "zero".into(),
            category: MaterialCategory::Steel,
            young: 0.0,
            poisson: 0.0,
            density: 0.0,
            fc: Some(0.0),
            fy: Some(0.0),
            strength_factor: Some(0.0),
            concrete_class: Default::default()
        })
    ));
    for field in [
        MaterialField::Young,
        MaterialField::Poisson,
        MaterialField::Density,
        MaterialField::Fc,
        MaterialField::Fy,
        MaterialField::StrengthFactor,
    ] {
        for value in [-0.0, 0.0] {
            let before = model.clone();
            let revision = undo.revision();
            assert!(undo.run(
                &mut model,
                Box::new(SetMaterialField {
                    id: MaterialId(0),
                    field,
                    value: Some(value)
                })
            ));
            assert_eq!(undo.revision(), revision + 1);
            let after = model.clone();
            undo.undo(&mut model);
            assert!(model.eq_ignoring_dofmap(&before));
            assert_eq!(bits(&model, field), bits(&before, field));
            undo.redo(&mut model);
            assert!(model.eq_ignoring_dofmap(&after));
            assert_eq!(bits(&model, field), value.to_bits());
            assert!(!undo.run(
                &mut model,
                Box::new(SetMaterialField {
                    id: MaterialId(0),
                    field,
                    value: Some(value)
                })
            ));
        }
    }
}

#[test]
fn issue546_repairs_nonfinite_material_values_restore_bits() {
    use MaterialField::*;
    fn bits(m: &sepika_core::model::Material) -> [Option<u64>; 6] {
        [
            Some(m.young),
            Some(m.poisson),
            Some(m.density),
            m.fc,
            m.fy,
            m.strength_factor,
        ]
        .map(|v| v.map(f64::to_bits))
    }
    for field in [Young, Poisson, Density, Fc, Fy, StrengthFactor] {
        for old in [
            f64::from_bits(0x7ff8_0000_0000_0123),
            f64::INFINITY,
            f64::NEG_INFINITY,
        ] {
            let mut model = Model::default();
            model.materials.push(sepika_core::model::Material {
                id: sepika_core::ids::MaterialId(0),
                name: "Fc24".into(),
                category: sepika_core::model::MaterialCategory::Concrete,
                concrete_class: sepika_core::units::ConcreteClass::Normal,
                young: 23000.0,
                poisson: 0.2,
                density: 2.4e-9,
                shear: None,
                fc: Some(24.0),
                fy: None,
                strength_factor: None,
            });
            model.materials[0].concrete_class = sepika_core::units::ConcreteClass::UserDefined;
            let m = &mut model.materials[0];
            match field {
                Young => m.young = old,
                Poisson => m.poisson = old,
                Density => m.density = old,
                Fc => m.fc = Some(old),
                Fy => m.fy = Some(old),
                StrengthFactor => m.strength_factor = Some(old),
            }
            let before = bits(&model.materials[0]);
            let mut undo = UndoStack::new();
            assert!(undo.run(
                &mut model,
                Box::new(SetMaterialField {
                    id: MaterialId(0),
                    field,
                    value: Some(204000.0),
                })
            ));
            let after = bits(&model.materials[0]);
            undo.undo(&mut model);
            assert_eq!(bits(&model.materials[0]), before);
            undo.redo(&mut model);
            assert_eq!(bits(&model.materials[0]), after);
            if field == Density {
                model.materials[0].young = f64::NAN;
            } else {
                model.materials[0].density = f64::NAN;
            }
            let revision = undo.revision();
            assert!(!undo.run(
                &mut model,
                Box::new(SetMaterialField {
                    id: MaterialId(0),
                    field,
                    value: Some(204000.0),
                })
            ));
            assert_eq!(undo.revision(), revision);
        }
    }
}

#[test]
fn add_member_rejects_frame_node_counts_without_changing_model_or_history() {
    for kind in [ElementKind::Beam, ElementKind::Brace { tension_only: true }] {
        let mut model = seeded_model(4, 1);
        let mut stack = UndoStack::new();
        assert!(stack.run(&mut model, Box::new(DeleteMember { id: ElemId(0) })));
        let snapshot = format!("{model:?}");
        let revision = stack.revision();
        for nodes in [
            vec![],
            vec![NodeId(0)],
            vec![NodeId(0), NodeId(2), NodeId(1)],
            vec![NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
            vec![NodeId(0), NodeId(0)],
        ] {
            let mut elem = seeded_model(2, 1).elements.remove(0);
            elem.kind = kind;
            elem.nodes = nodes.into();
            let reason = elem.validate_frame_node_count().unwrap_err().to_string();
            assert!(!stack.run(&mut model, Box::new(AddMember { elem })));
            assert_eq!(stack.last_error(), Some(reason.as_str()));
            assert_eq!(format!("{model:?}"), snapshot);
            assert_eq!(stack.revision(), revision);
            assert!(stack.can_undo() && !stack.can_redo());
        }
        stack.undo(&mut model);
        assert!(!stack.can_undo() && stack.can_redo());
        let restored = format!("{model:?}");
        let revision = stack.revision();
        let mut elem = seeded_model(2, 1).elements.remove(0);
        elem.id = ElemId(model.elements.len() as u32);
        elem.kind = kind;
        elem.nodes = vec![NodeId(0), NodeId(2), NodeId(1)].into();
        let reason = elem.validate_frame_node_count().unwrap_err().to_string();
        assert!(!stack.run(&mut model, Box::new(AddMember { elem })));
        assert_eq!(stack.last_error(), Some(reason.as_str()));
        assert_eq!(format!("{model:?}"), restored);
        assert_eq!(stack.revision(), revision);
        assert!(!stack.can_undo() && stack.can_redo());
        stack.redo(&mut model);
        assert_eq!(format!("{model:?}"), snapshot);
        assert!(stack.can_undo() && !stack.can_redo());
    }
}

#[test]
fn lip_channel_geometry_edit_rejection_preserves_model_revision_and_redo() {
    use sepika_core::section_shape::SectionShape;
    let shape = |lip| SectionShape::SteelLipChannel {
        height: 150.0,
        width: 75.0,
        lip,
        thick: 2.3,
    };
    let mut model = Model::default();
    let mut section = shape(20.0).to_section(SectionId(0), "LC544".into());
    section.frame_use = Some(sepika_core::model::FrameSectionUse::Girder);
    model.sections.push(section);
    let initial = model.clone();
    let mut stack = UndoStack::new();
    assert!(stack.run(
        &mut model,
        Box::new(EditSectionShape {
            section: SectionId(0),
            new_shape: shape(30.0),
            frame_use: Some(sepika_core::model::FrameSectionUse::Girder),
        })
    ));
    let edited = model.clone();
    stack.undo(&mut model);
    assert!(model.eq_ignoring_dofmap(&initial));
    let revision = stack.revision();
    for lip in [75.0, 75.001, 80.0, 100.0] {
        for command in [
            Box::new(EditSectionShape {
                section: SectionId(0),
                new_shape: shape(lip),
                frame_use: Some(sepika_core::model::FrameSectionUse::Girder),
            }) as Box<dyn EditCommand>,
            Box::new(AddSectionShape {
                new_id: SectionId(1),
                name: "bad544".into(),
                floor: None,
                shape: shape(lip),
                frame_use: Some(sepika_core::model::FrameSectionUse::Girder),
            }),
        ] {
            assert!(!stack.run(&mut model, command));
            let reason = stack.last_error().unwrap();
            assert!(
                reason.contains("H=150") && reason.contains("C="),
                "{reason}"
            );
            assert!(model.eq_ignoring_dofmap(&initial));
            assert_eq!(stack.revision(), revision);
            assert!(stack.can_redo() && !stack.can_undo());
        }
    }
    stack.redo(&mut model);
    assert!(model.eq_ignoring_dofmap(&edited));
    stack.undo(&mut model);
    assert!(model.eq_ignoring_dofmap(&initial));
}

mod rc_section_purpose {
    use super::*;
    use sepika_core::model::{FrameSectionUse, SecondaryMemberKind, WallRegion};
    use sepika_core::section_shape::*;

    fn shapes() -> Vec<(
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
                        main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
                        top: vec![3],
                        bottom: vec![4],
                        cover: 40.0,
                        stirrup: BeamStirrup {
                            dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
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
                        main_dia: sepika_core::section_shape::RebarSize::DiameterMm(19.0),
                        x: vec![4],
                        y: vec![4],
                        cover: 40.0,
                        hoop: RectColumnHoop {
                            dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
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
                        main_dia: sepika_core::section_shape::RebarSize::DiameterMm(19.0),
                        count: 12,
                        cover: 40.0,
                        hoop: CircleColumnHoop {
                            dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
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

    fn reject_unchanged(model: &Model, command: Box<dyn EditCommand>, reason: &str) {
        let mut actual = model.clone();
        let mut stack = UndoStack::new();
        assert!(stack.run(
            &mut actual,
            Box::new(SetSectionName {
                id: SectionId(0),
                name: "履歴対照".into(),
                floor: None,
            })
        ));
        stack.undo(&mut actual);
        let before = actual.clone();
        let revision = stack.revision();
        let redo = stack.redo_label().map(str::to_owned);
        assert!(!stack.run(&mut actual, command));
        assert!(
            stack
                .last_error()
                .is_some_and(|error| error.contains(reason)),
            "{:?}",
            stack.last_error()
        );
        assert!(actual.eq_ignoring_dofmap(&before));
        assert_eq!(stack.revision(), revision);
        assert_eq!(stack.redo_label(), redo.as_deref());
        assert!(!stack.can_undo());
        assert!(stack.id_changes().is_empty());
    }

    #[test]
    fn rc_shape_creation_and_edit_reject_incompatible_explicit_frame_use() {
        for (shape, correct, _, reason) in shapes() {
            shape.validate_rebar().unwrap();
            for wrong in [
                FrameSectionUse::Girder,
                FrameSectionUse::Column,
                FrameSectionUse::Brace,
            ]
            .into_iter()
            .filter(|usage| *usage != correct)
            {
                let mut model = seeded_model(2, 0);
                model.sections.push(bare_section(SectionId(0), None));
                reject_unchanged(
                    &model,
                    Box::new(AddSectionShape {
                        shape: shape.clone(),
                        new_id: SectionId(1),
                        name: "RC".into(),
                        floor: None,
                        frame_use: Some(wrong),
                    }),
                    reason,
                );
                reject_unchanged(
                    &model,
                    Box::new(EditSectionShape {
                        section: SectionId(0),
                        new_shape: shape.clone(),
                        frame_use: Some(wrong),
                    }),
                    reason,
                );
                let mut section = shape.clone().to_section(SectionId(1), "RCカタログ".into());
                section.frame_use = Some(wrong);
                reject_unchanged(&model, Box::new(AddCatalogSection { section }), reason);
            }
        }
    }

    #[test]
    fn rc_secondary_inverse_kinds_reject_creation_assignment_and_referenced_shape_edit() {
        for (shape, correct, wrong_kind, reason) in shapes() {
            {
                let usage = Some(correct);
                for assigned in [false, true] {
                    let mut model = seeded_model(4, 1);
                    model.sections.push(bare_section(SectionId(0), None));
                    model.sections[0].frame_use = Some(wrong_kind.section_use());
                    let mut section = shape.clone().to_section(SectionId(1), "RC".into());
                    section.frame_use = usage;
                    model.sections.push(section);
                    let mut sm = make_sm(1, wrong_kind);
                    sm.section = Some(SectionId(0));
                    match (wrong_kind, assigned) {
                        (SecondaryMemberKind::Beam, false) => {
                            model.unassigned_beams.push(sm.clone())
                        }
                        (SecondaryMemberKind::Post, false) => {
                            model.unassigned_posts.push(sm.clone())
                        }
                        (SecondaryMemberKind::Beam, true) => {
                            let mut region = FloorRegion::new(FloorRegionId(0), vec![]);
                            region.secondary_beams.push(sm.clone());
                            model.floor_regions.push(region);
                        }
                        (SecondaryMemberKind::Post, true) => {
                            let mut region = WallRegion::new(WallRegionId(0), vec![]);
                            region.posts.push(sm.clone());
                            model.wall_regions.push(region);
                        }
                    }
                    let mut candidate = sm;
                    candidate.id = SecondaryMemberId(2);
                    candidate.section = Some(SectionId(1));
                    let mut commands: Vec<Box<dyn EditCommand>> = vec![
                        Box::new(EditSectionShape {
                            section: SectionId(0),
                            new_shape: shape.clone(),
                            frame_use: Some(wrong_kind.section_use()),
                        }),
                        Box::new(PlaceSecondaryMember {
                            parent: SecondaryParent::Unassigned,
                            kind: wrong_kind,
                            ends: candidate.ends,
                            section: candidate.section,
                            name: "逆用途".into(),
                        }),
                    ];
                    commands.push(match wrong_kind {
                        SecondaryMemberKind::Beam => Box::new(AddUnassignedBeam {
                            sm: candidate.clone(),
                        }),
                        SecondaryMemberKind::Post => Box::new(AddUnassignedPost {
                            sm: candidate.clone(),
                        }),
                    });
                    if assigned {
                        commands.push(match wrong_kind {
                            SecondaryMemberKind::Beam => Box::new(SetFloorRegionBeamSection {
                                region: FloorRegionId(0),
                                index: 0,
                                section: Some(SectionId(1)),
                            }),
                            SecondaryMemberKind::Post => Box::new(SetWallRegionPostSection {
                                region: WallRegionId(0),
                                index: 0,
                                section: Some(SectionId(1)),
                            }),
                        });
                        commands.push(match wrong_kind {
                            SecondaryMemberKind::Beam => Box::new(SetFloorRegionSecondaryBeams {
                                region: FloorRegionId(0),
                                beams: vec![candidate],
                            }),
                            SecondaryMemberKind::Post => Box::new(SetWallRegionPosts {
                                region: WallRegionId(0),
                                posts: vec![candidate],
                            }),
                        });
                    }
                    for command in commands {
                        reject_unchanged(&model, command, reason);
                    }
                    let mut malformed = model.clone();
                    let target = match wrong_kind {
                        SecondaryMemberKind::Beam if assigned => {
                            &mut malformed.floor_regions[0].secondary_beams[0]
                        }
                        SecondaryMemberKind::Post if assigned => {
                            &mut malformed.wall_regions[0].posts[0]
                        }
                        SecondaryMemberKind::Beam => &mut malformed.unassigned_beams[0],
                        SecondaryMemberKind::Post => &mut malformed.unassigned_posts[0],
                    };
                    target.section = Some(SectionId(1));
                    let error = malformed.validate().unwrap_err().to_string();
                    assert!(
                        error.contains(reason)
                            && error.contains("SecondaryMemberId(1)")
                            && error.contains("SectionId(1)"),
                        "{error}"
                    );
                }
            }
        }
    }

    #[test]
    fn rc_primary_inverse_use_is_rejected_before_member_creation_or_assignment() {
        for (shape, correct, _, reason) in shapes() {
            let wrong = if correct == FrameSectionUse::Column {
                FrameSectionUse::Girder
            } else {
                FrameSectionUse::Column
            };
            let mut model = seeded_model(2, 1);
            model.sections.push(bare_section(SectionId(0), None));
            let mut section = shape.to_section(SectionId(1), "逆用途".into());
            section.frame_use = Some(wrong);
            model.sections.push(section);
            let mut element = model.elements[0].clone();
            element.id = ElemId(1);
            element.section = Some(SectionId(1));
            for command in [
                Box::new(AddMember { elem: element }) as Box<dyn EditCommand>,
                Box::new(SetElementSection {
                    elem: ElemId(0),
                    section: Some(SectionId(1)),
                }),
            ] {
                let mut actual = model.clone();
                let inverse = command.apply(&mut actual);
                assert!(inverse
                    .rejection()
                    .is_some_and(|error| error.contains(reason)));
                assert!(actual.eq_ignoring_dofmap(&model));
            }
            let error = model.validate_section_uses().unwrap_err().to_string();
            assert!(
                error.contains(reason) && error.contains("SectionId(1)"),
                "{error}"
            );
        }
    }
}

#[test]
fn adding_a_floor_requires_known_existing_fl_without_reordering_partial_input() {
    let mut model = story_edit_model(
        &[0.0, 3000.0, 6000.0],
        &[("A", 0.0), ("B", 3000.0), ("C", 6000.0)],
    );
    model.nodes[1].story = Some(StoryId(1));
    let mut slave = model.nodes[1].clone();
    slave.id = NodeId(3);
    slave.coord[0] = 100.0;
    model.nodes.push(slave);
    model
        .constraints
        .push(sepika_core::model::Constraint::rigid_diaphragm(
            StoryId(1),
            NodeId(1),
            vec![NodeId(3)],
        ));
    let complete = model.clone();
    let mut undo = UndoStack::new();
    assert!(undo.run(
        &mut model,
        Box::new(SetStoryLevel {
            story: StoryId(1),
            name: "B".into(),
            elevation: None,
            sl_offset_mm: Some(0.0)
        })
    ));
    let partial = model.clone();
    let revision = undo.revision();
    assert!(!undo.run(
        &mut model,
        Box::new(AddStory {
            name: "D".into(),
            elevation: Some(9000.0),
            sl_offset_mm: Some(0.0)
        })
    ));
    let error = undo.last_error().unwrap();
    assert!(error.contains("階 1") && error.contains("FL"), "{error}");
    assert_eq!(undo.revision(), revision);
    assert!(model.eq_ignoring_dofmap(&partial));
    model.validate_reference_ids().unwrap();
    undo.undo(&mut model);
    assert!(model.eq_ignoring_dofmap(&complete));
    undo.redo(&mut model);
    assert!(model.eq_ignoring_dofmap(&partial));
    assert!(undo.run(
        &mut model,
        Box::new(SetStoryLevel {
            story: StoryId(1),
            name: "B".into(),
            elevation: Some(3000.0),
            sl_offset_mm: Some(0.0)
        })
    ));
    assert!(model.eq_ignoring_dofmap(&complete));
    assert!(undo.run(
        &mut model,
        Box::new(AddStory {
            name: "D".into(),
            elevation: Some(9000.0),
            sl_offset_mm: Some(0.0)
        })
    ));
    assert_eq!(
        model
            .stories
            .iter()
            .map(|s| (s.id, s.name.as_str()))
            .collect::<Vec<_>>(),
        vec![
            (StoryId(0), "A"),
            (StoryId(1), "B"),
            (StoryId(2), "C"),
            (StoryId(3), "D")
        ]
    );
    assert_eq!(model.nodes, complete.nodes);
    assert_eq!(model.constraints, complete.constraints);
    model.validate_reference_ids().unwrap();
    let added = model.clone();
    undo.undo(&mut model);
    assert!(model.eq_ignoring_dofmap(&complete));
    undo.redo(&mut model);
    assert!(model.eq_ignoring_dofmap(&added));
}

#[test]
fn built_box_edit_undo_redo_and_renumber_preserve_horizontal_thickness() {
    use sepika_core::model::{FrameSectionUse, PropertyBasis, Section};
    use sepika_core::section_shape::SectionShape;
    let shape = |t2| SectionShape::SteelBox {
        height: 300.0,
        width: 200.0,
        thick: 9.0,
        horizontal_thick: t2,
        corner_r: Some(0.0),
    };
    let mut model = seeded_model(2, 1);
    model.sections.push(Section {
        frame_use: Some(FrameSectionUse::Girder),
        ..Section::zero(SectionId(0), "未使用".into())
    });
    let mut s = shape(9.0).to_section(SectionId(1), "BOX".into());
    s.frame_use = Some(FrameSectionUse::Girder);
    model.sections.push(s.clone());
    model.elements[0].section = Some(SectionId(1));
    let mut stack = UndoStack::new();
    assert!(stack.run(
        &mut model,
        Box::new(EditSectionShape {
            section: SectionId(1),
            new_shape: shape(12.0),
            frame_use: Some(FrameSectionUse::Girder)
        })
    ));
    let edited = model.sections[1].clone();
    assert_eq!(
        (edited.area, edited.iy, edited.iz),
        (9768.0, 131127264.0, 61342936.0)
    );
    assert_eq!(edited.property_basis.as_y, PropertyBasis::PendingShape);
    assert_eq!(
        edited.shape.as_ref().unwrap().box_thicknesses(),
        Some((9.0, 12.0))
    );
    stack.undo(&mut model);
    assert_eq!(model.sections[1], s);
    stack.redo(&mut model);
    assert_eq!(model.sections[1], edited);
    assert!(stack.run(&mut model, Box::new(DeleteSection { id: SectionId(0) })));
    assert_eq!(model.elements[0].section, Some(SectionId(0)));
    assert_eq!(model.sections[0].shape, edited.shape);
    assert_eq!(model.sections[0].area, 9768.0);
    stack.undo(&mut model);
    assert_eq!(model.sections[1], edited);
}

#[test]
fn 直接適用する入れ子複合操作も子の拒否で全変更を破棄する() {
    struct Reject;
    impl EditCommand for Reject {
        fn apply(&self, _model: &mut Model) -> Box<dyn EditCommand> {
            Box::new(RejectedEdit("子の拒否理由".into()))
        }
        fn label(&self) -> &str {
            "拒否"
        }
    }
    let mut model = seeded_model(2, 1);
    let before = model.clone();
    let inverse = CompositeCommand {
        label: "直接適用".into(),
        children: vec![Box::new(CompositeCommand {
            label: "内側".into(),
            children: vec![
                Box::new(SetNodeCoord {
                    node: NodeId(1),
                    coord: [2000.0, 0.0, 0.0],
                }),
                Box::new(Reject),
            ],
        })],
    }
    .apply(&mut model);
    assert_eq!(inverse.rejection(), Some("子の拒否理由"));
    assert!(model.eq_ignoring_dofmap(&before));
}

#[test]
fn undo既定上限は最後の百編集を保持する() {
    let mut model = seeded_model(1, 0);
    let mut undo = UndoStack::new();
    for index in 1..=101 {
        assert!(undo.run(
            &mut model,
            Box::new(SetNodeCoord {
                node: NodeId(0),
                coord: [f64::from(index), 0.0, 0.0],
            })
        ));
    }
    for _ in 0..100 {
        undo.undo(&mut model);
    }
    assert_eq!(model.nodes[0].coord, [1.0, 0.0, 0.0]);
    assert!(!undo.can_undo());
    assert_eq!(undo.revision(), 201);
    undo.undo(&mut model);
    assert_eq!(undo.revision(), 201);
    undo.redo(&mut model);
    assert_eq!(model.nodes[0].coord, [2.0, 0.0, 0.0]);
    assert_eq!(undo.revision(), 202);
}

#[test]
fn misc740_他部材の削除再採番でも代表内柱の実体を維持する() {
    use sepika_core::model::MiscWallRepresentativeColumn;
    let mut model = seeded_model(3, 2);
    model.stories.push(make_story(0, None));
    model.stress_cfg.misc_wall_representatives = vec![MiscWallRepresentativeColumn {
        story: StoryId(0),
        column: ElemId(1),
    }];
    let mut undo = UndoStack::new();
    assert!(undo.run(&mut model, Box::new(DeleteMember { id: ElemId(0) })));
    assert_eq!(
        model.stress_cfg.misc_wall_representatives[0].column,
        ElemId(0)
    );
    assert_eq!(model.elements[0].nodes.as_slice(), &[NodeId(1), NodeId(2)]);
    assert!(!undo.run(&mut model, Box::new(DeleteMember { id: ElemId(0) })));
    undo.undo(&mut model);
    assert_eq!(
        model.stress_cfg.misc_wall_representatives[0].column,
        ElemId(1)
    );
    assert_eq!(model.elements[1].nodes.as_slice(), &[NodeId(1), NodeId(2)]);
}

#[test]
fn misc740_階挿入とundoで代表内柱の対象階を維持する() {
    use sepika_core::model::MiscWallRepresentativeColumn;
    let mut model = story_edit_model(&[0.0, 3000.0], &[("1F", 0.0), ("RF", 3000.0)]);
    model.stress_cfg.misc_wall_representatives = vec![MiscWallRepresentativeColumn {
        story: StoryId(1),
        column: ElemId(0),
    }];
    let mut undo = UndoStack::new();
    assert!(undo.run(
        &mut model,
        Box::new(AddStory {
            name: "2F".into(),
            elevation: Some(1500.0),
            sl_offset_mm: Some(0.0)
        })
    ));
    assert_eq!(
        model.stress_cfg.misc_wall_representatives[0].story,
        StoryId(2)
    );
    assert!(!undo.run(&mut model, Box::new(DeleteStory { story: StoryId(2) })));
    undo.undo(&mut model);
    assert_eq!(
        model.stress_cfg.misc_wall_representatives[0].story,
        StoryId(1)
    );
}

#[test]
fn non_finite_member_details_leave_model_and_both_histories_unchanged() {
    use sepika_core::model::{Haunch, JointKind, MemberDetailAttr, MemberJoint};
    let valid = MemberDetailAttr {
        elem: ElemId(0),
        haunch_i: Some(Haunch {
            length: 700.25,
            depth_increase: -200.125,
            width_increase: 0.0,
            qd1_face: None,
        }),
        haunch_j: Some(Haunch {
            length: 500.75,
            depth_increase: 100.625,
            width_increase: 25.875,
            qd1_face: None,
        }),
        joints: vec![MemberJoint {
            distance: 1000.25,
            kind: JointKind::Site,
        }],
    };
    for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        for field in 0..7 {
            let mut model = seeded_model(2, 1);
            let mut stack = UndoStack::new();
            assert!(stack.run(
                &mut model,
                Box::new(SetMemberDetailAttr {
                    attr: valid.clone()
                })
            ));
            assert!(stack.run(
                &mut model,
                Box::new(RemoveMemberDetailAttr { elem: valid.elem })
            ));
            stack.undo(&mut model);
            let baseline = model.clone();
            let revision = stack.revision();
            let mut invalid = valid.clone();
            match field {
                0 => invalid.haunch_i.as_mut().unwrap().length = value,
                1 => invalid.haunch_i.as_mut().unwrap().depth_increase = value,
                2 => invalid.haunch_i.as_mut().unwrap().width_increase = value,
                3 => invalid.haunch_j.as_mut().unwrap().length = value,
                4 => invalid.haunch_j.as_mut().unwrap().depth_increase = value,
                5 => invalid.haunch_j.as_mut().unwrap().width_increase = value,
                _ => invalid.joints[0].distance = value,
            }
            let command = SetMemberDetailAttr { attr: invalid };
            let inverse = command.apply(&mut model);
            assert!(inverse.rejection().unwrap().contains("有限"));
            assert!(model.eq_ignoring_dofmap(&baseline));
            assert!(!stack.run(&mut model, Box::new(command)));
            assert!(stack.last_error().unwrap().contains("有限"));
            assert!(model.eq_ignoring_dofmap(&baseline));
            assert_eq!(stack.revision(), revision);
            assert!(stack.can_undo());
            assert!(stack.can_redo());
            stack.redo(&mut model);
            assert!(model.member_detail_attrs.is_empty());
            stack.undo(&mut model);
            assert!(model.eq_ignoring_dofmap(&baseline));
            stack.undo(&mut model);
            assert!(model.member_detail_attrs.is_empty());
        }
    }
}

#[test]
fn member_details_reject_incomplete_or_invalid_haunch_qd1_input_without_an_edit() {
    use sepika_core::model::{Haunch, HaunchQd1Face, HaunchQd1Tension, MemberDetailAttr};

    let valid = HaunchQd1Face {
        distance_mm: 250.0,
        width_mm: 400.0,
        depth_mm: 800.0,
        top: HaunchQd1Tension {
            area_mm2: 859.5,
            yield_strength_n_mm2: 385.0,
            effective_depth_mm: 750.0,
        },
        bottom: HaunchQd1Tension {
            area_mm2: 1_146.0,
            yield_strength_n_mm2: 385.0,
            effective_depth_mm: 730.0,
        },
    };
    let mut model = seeded_model(2, 1);
    let mut stack = UndoStack::new();
    let baseline = model.clone();
    let mut attr = MemberDetailAttr::new(ElemId(0));
    let invalid = [
        (
            HaunchQd1Face {
                distance_mm: -1.0,
                ..valid
            },
            "距離",
        ),
        (
            HaunchQd1Face {
                width_mm: f64::INFINITY,
                ..valid
            },
            "実幅",
        ),
        (
            HaunchQd1Face {
                top: HaunchQd1Tension {
                    yield_strength_n_mm2: f64::NAN,
                    ..valid.top
                },
                ..valid
            },
            "上端引張",
        ),
        (
            HaunchQd1Face {
                bottom: HaunchQd1Tension {
                    effective_depth_mm: 800.0,
                    ..valid.bottom
                },
                ..valid
            },
            "下端引張",
        ),
        (
            HaunchQd1Face {
                top: HaunchQd1Tension {
                    effective_depth_mm: 50.0,
                    ..valid.top
                },
                ..valid
            },
            "重心",
        ),
    ];
    for (face, expected_reason) in invalid {
        attr.haunch_i = Some(Haunch {
            length: 600.0,
            depth_increase: 200.0,
            width_increase: 50.0,
            qd1_face: Some(face),
        });
        assert!(!stack.run(
            &mut model,
            Box::new(SetMemberDetailAttr { attr: attr.clone() })
        ));
        assert!(stack.last_error().unwrap().contains(expected_reason));
        assert!(model.eq_ignoring_dofmap(&baseline));
        assert!(!stack.can_undo() && !stack.can_redo());
    }
    attr.haunch_i.as_mut().unwrap().qd1_face = Some(valid);
    assert!(stack.run(
        &mut model,
        Box::new(SetMemberDetailAttr { attr: attr.clone() })
    ));
    assert_eq!(model.member_detail(ElemId(0)), Some(&attr));
    stack.undo(&mut model);
    assert!(model.eq_ignoring_dofmap(&baseline));
}

#[test]
fn undo_rejects_non_finite_old_member_detail_without_consuming_history() {
    use sepika_core::model::{Haunch, MemberDetailAttr};
    let mut model = seeded_model(2, 1);
    let mut old = MemberDetailAttr {
        elem: ElemId(0),
        haunch_i: Some(Haunch {
            length: f64::NAN,
            depth_increase: 0.0,
            width_increase: 0.0,
            qd1_face: None,
        }),
        haunch_j: None,
        joints: Vec::new(),
    };
    model.member_detail_attrs.push(old.clone());
    old.haunch_i.as_mut().unwrap().length = 700.25;
    let mut stack = UndoStack::new();
    assert!(stack.run(&mut model, Box::new(SetMemberDetailAttr { attr: old })));
    let baseline = model.clone();
    let revision = stack.revision();
    stack.undo(&mut model);
    assert!(stack.last_error().unwrap().contains("i端ハンチ長は有限"));
    assert!(model.eq_ignoring_dofmap(&baseline));
    assert_eq!(stack.revision(), revision);
    assert!(stack.can_undo());
    assert!(!stack.can_redo());
}

#[test]
fn lumped_fit_intervals_undo_redo_preserves_other_directions() {
    use sepika_core::model::{LumpedSkeletonInterval, LumpedVibrationDir};
    let y = LumpedSkeletonInterval {
        story: StoryId(0),
        dir: LumpedVibrationDir::Y,
        interval_mm: [2.0, 4.0],
    };
    let x = LumpedSkeletonInterval {
        story: StoryId(1),
        dir: LumpedVibrationDir::X,
        interval_mm: [3.0, 6.0],
    };
    let mut model = Model {
        lumped_skeleton_intervals: vec![y],
        ..Default::default()
    };
    let mut stack = UndoStack::new();
    stack.run(
        &mut model,
        Box::new(SetLumpedSkeletonIntervals {
            intervals: vec![y, x],
        }),
    );
    assert_eq!(model.lumped_skeleton_intervals, vec![y, x]);
    stack.undo(&mut model);
    assert_eq!(model.lumped_skeleton_intervals, vec![y]);
    stack.redo(&mut model);
    assert_eq!(model.lumped_skeleton_intervals, vec![y, x]);
}

#[test]
fn story_edits_keep_lumped_intervals_on_their_original_floor_and_restore_deleted_settings() {
    use sepika_core::model::{LumpedSkeletonInterval, LumpedVibrationDir, Story};
    let interval = LumpedSkeletonInterval {
        story: StoryId(1),
        dir: LumpedVibrationDir::X,
        interval_mm: [12.0, 30.0],
    };
    let mut model = Model {
        stories: vec![
            Story::new(StoryId(0), "Base".into(), Some(0.0), Some(0.0)),
            Story::new(StoryId(1), "Original".into(), Some(3000.0), Some(0.0)),
            Story::new(StoryId(2), "Top".into(), Some(6000.0), Some(0.0)),
        ],
        lumped_skeleton_intervals: vec![interval],
        ..Default::default()
    };
    let mut stack = UndoStack::new();
    stack.run(
        &mut model,
        Box::new(AddStory {
            name: "Inserted".into(),
            elevation: Some(1500.0),
            sl_offset_mm: Some(0.0),
        }),
    );
    assert_eq!(model.stories[2].name, "Original");
    assert_eq!(model.lumped_skeleton_intervals[0].story, StoryId(2));
    stack.undo(&mut model);
    assert_eq!(model.lumped_skeleton_intervals, vec![interval]);
    stack.redo(&mut model);
    assert_eq!(model.lumped_skeleton_intervals[0].story, StoryId(2));
    stack.run(
        &mut model,
        Box::new(SetStoryLevel {
            story: StoryId(2),
            name: "Original".into(),
            elevation: Some(3500.0),
            sl_offset_mm: Some(0.0),
        }),
    );
    assert_eq!(model.stories[2].name, "Original");
    assert_eq!(model.lumped_skeleton_intervals[0].story, StoryId(2));
    stack.undo(&mut model);
    assert_eq!(model.lumped_skeleton_intervals[0].story, StoryId(2));
    stack.run(&mut model, Box::new(DeleteStory { story: StoryId(1) }));
    assert_eq!(model.stories[1].name, "Original");
    assert_eq!(model.lumped_skeleton_intervals[0].story, StoryId(1));
    stack.undo(&mut model);
    assert_eq!(model.lumped_skeleton_intervals[0].story, StoryId(2));
    stack.run(&mut model, Box::new(DeleteStory { story: StoryId(2) }));
    assert!(model.lumped_skeleton_intervals.is_empty());
    stack.undo(&mut model);
    assert_eq!(model.lumped_skeleton_intervals[0].story, StoryId(2));
    stack.redo(&mut model);
    assert!(model.lumped_skeleton_intervals.is_empty());
}

#[path = "../../sepika-core/tests/support/secondary_materialization_model.rs"]
mod beam_offsets_fixture;

#[test]
fn xyz_offset_length_edit_preserves_manual_load_extent_intent_and_undo() {
    use sepika_core::model::{LoadCase, LoadCaseKind, MemberLoad, MemberLoadKind, SupportMemberId};
    let mut model = beam_offsets_fixture::model();
    model.elements[0].end_offsets_mm = [[0.0; 3]; 2];
    model.load_cases.push(LoadCase {
        id: sepika_core::ids::LoadCaseId(0),
        name: "手動".into(),
        kind: LoadCaseKind::Dead,
        origin: Default::default(),
        nodal: vec![],
        member: vec![
            MemberLoad::full_length_uniform(ElemId(0), [0.0, 0.0, -1.0], 6000.0, 2.0),
            MemberLoad::manual(
                ElemId(0),
                [0.0, 0.0, -1.0],
                MemberLoadKind::Point {
                    a: 5900.0,
                    p: 1000.0,
                },
            ),
        ],
    });
    let original = model.clone();
    let mut stack = UndoStack::new();
    assert!(stack.run(
        &mut model,
        Box::new(crate::SetMemberEndOffsets {
            member: SupportMemberId::Primary(ElemId(0)),
            value: [[0.0; 3], [0.0, 0.0, 300.0]]
        })
    ));
    assert!((model.member_length(&model.elements[0]) - 6007.49531835024).abs() < 1e-10);
    assert!(
        matches!(model.load_cases[0].member[0].kind, MemberLoadKind::Distributed { a: 0.0, b, w1: 2.0, w2: 2.0 } if (b - 6007.49531835024).abs() < 1e-10)
    );
    assert_eq!(
        model.load_cases[0].member[1],
        original.load_cases[0].member[1]
    );
    let edited = model.clone();
    assert!(!stack.run(
        &mut model,
        Box::new(crate::SetMemberEndOffsets {
            member: SupportMemberId::Primary(ElemId(0)),
            value: [[0.0; 3], [-200.0, 0.0, 0.0]]
        })
    ));
    assert!(model.eq_ignoring_dofmap(&edited));
    stack.undo(&mut model);
    assert!(model.eq_ignoring_dofmap(&original));
    stack.redo(&mut model);
    assert!(model.eq_ignoring_dofmap(&edited));
}

#[test]
fn secondary_add_and_list_replace_reject_zero_display_length_without_model_or_history_changes() {
    use sepika_core::model::FloorRegion;
    let mut model = beam_offsets_fixture::model();
    model.floor_regions.push(FloorRegion {
        id: FloorRegionId(0),
        name: String::new(),
        boundary: vec![],
        secondary_beams: vec![],
        slab_ids: vec![],
    });
    let original = model.clone();
    let mut member = model.unassigned_beams[0].clone();
    member.id = sepika_core::ids::SecondaryMemberId(10);
    member.end_offsets_mm = [[0.0; 3], [-6000.0, 0.0, 0.0]];
    let mut stack = UndoStack::new();
    for command in [
        Box::new(AddUnassignedBeam { sm: member.clone() }) as Box<dyn EditCommand>,
        Box::new(SetFloorRegionSecondaryBeams {
            region: FloorRegionId(0),
            beams: vec![member],
        }),
    ] {
        assert!(!stack.run(&mut model, command));
        assert_eq!(stack.revision(), 0);
        let reason = stack.last_error().unwrap();
        assert!(
            reason.contains("ID 10") && reason.contains("実材軸長"),
            "{reason}"
        );
        assert!(model.eq_ignoring_dofmap(&original));
        assert!(!stack.can_undo());
    }
}

#[test]
fn secondary_anchor_edit_preserves_offsets_and_rejects_zero_display_length_atomically() {
    use sepika_core::ids::SecondaryMemberId;
    use sepika_core::model::{SecondaryMemberAnchor, SecondaryMemberEnds, SupportMemberId};
    let mut model = beam_offsets_fixture::model();
    model.unassigned_beams[0].end_offsets_mm = [[0.0; 3], [-3000.0, 0.0, 0.0]];
    let original = model.clone();
    let mut stack = UndoStack::new();
    let ends = |position| {
        SecondaryMemberEnds::Supported([
            SecondaryMemberAnchor {
                support: SupportMemberId::Primary(ElemId(1)),
                position: 0.0,
            },
            SecondaryMemberAnchor {
                support: SupportMemberId::Primary(ElemId(0)),
                position,
            },
        ])
    };
    assert!(!stack.run(
        &mut model,
        Box::new(SetSecondaryMemberEnds {
            member: SecondaryMemberId(0),
            ends: ends(0.5),
        })
    ));
    let reason = stack.last_error().unwrap();
    assert!(
        reason.contains("ID 0") && reason.contains("実材軸長"),
        "{reason}"
    );
    assert_eq!(stack.revision(), 0);
    assert!(!stack.can_undo());
    assert!(model.eq_ignoring_dofmap(&original));
    assert!(stack.run(
        &mut model,
        Box::new(SetSecondaryMemberEnds {
            member: SecondaryMemberId(0),
            ends: ends(0.75),
        })
    ));
    assert_eq!(
        model.unassigned_beams[0].end_offsets_mm,
        original.unassigned_beams[0].end_offsets_mm
    );
    let edited = model.clone();
    stack.undo(&mut model);
    assert!(model.eq_ignoring_dofmap(&original));
    stack.redo(&mut model);
    assert!(model.eq_ignoring_dofmap(&edited));
}

#[test]
fn secondary_support_reversal_keeps_physical_end_offsets_and_undo_redo() {
    use sepika_core::ids::SecondaryMemberId;
    use sepika_core::model::{EndSupport, SupportMemberId};
    let mut model = beam_offsets_fixture::model();
    model.unassigned_beams[0].end_offsets_mm = [[0.0; 3], [6000.0, 0.0, 0.0]];
    model.unassigned_beams[0].gravity_end_shares = Some([0.0, 1.0]);
    let member = SupportMemberId::Secondary(SecondaryMemberId(0));
    let original_ends = model.beam_placement(member).unwrap().actual_ends;
    let original = model.clone();
    let mut stack = UndoStack::new();
    assert!(stack.run(
        &mut model,
        Box::new(SetSecondaryMemberEndSupport {
            member: SecondaryMemberId(0),
            end_support: [EndSupport::Free, EndSupport::Supported],
        })
    ));
    model.validate().unwrap();
    assert_eq!(
        model.beam_placement(member).unwrap().actual_ends,
        [original_ends[1], original_ends[0]]
    );
    assert_eq!(
        model.unassigned_beams[0].end_offsets_mm,
        [[6000.0, 0.0, 0.0], [0.0; 3]]
    );
    assert_eq!(
        model.unassigned_beams[0].gravity_end_shares,
        Some([1.0, 0.0])
    );
    let edited = model.clone();
    stack.undo(&mut model);
    assert!(model.eq_ignoring_dofmap(&original));
    stack.redo(&mut model);
    assert!(model.eq_ignoring_dofmap(&edited));
}

#[test]
fn column_offsets_validate_candidate_and_undo_can_restore_zero_after_a_wall_is_added() {
    let mut model = beam_offsets_fixture::model();
    model.sections[0].frame_use = Some(sepika_core::model::FrameSectionUse::Column);
    model.elements[0].end_offsets_mm = [[0.0; 3]; 2];
    let mut stack = UndoStack::default();
    stack.run(
        &mut model,
        Box::new(SetMemberEndOffsets {
            member: sepika_core::model::SupportMemberId::Primary(ElemId(0)),
            value: [[100.0, 0.0, 0.0]; 2],
        }),
    );
    assert_eq!(model.elements[0].end_offsets_mm, [[100.0, 0.0, 0.0]; 2]);
    let mut wall = model.elements[0].clone();
    wall.id = ElemId(3);
    wall.kind = ElementKind::Wall;
    wall.nodes = vec![NodeId(0), NodeId(1), NodeId(3), NodeId(2)].into();
    wall.end_offsets_mm = [[0.0; 3]; 2];
    model.elements.push(wall);
    stack.undo(&mut model);
    assert_eq!(model.elements[0].end_offsets_mm, [[0.0; 3]; 2]);
    let command = SetMemberEndOffsets {
        member: sepika_core::model::SupportMemberId::Primary(ElemId(0)),
        value: [[100.0, 0.0, 0.0]; 2],
    };
    let rejected = command.apply(&mut model);
    assert!(rejected
        .rejection()
        .is_some_and(|reason| reason.contains("柱 ID 0") && reason.contains("壁要素 ID 3")));
    assert_eq!(model.elements[0].end_offsets_mm, [[0.0; 3]; 2]);
}
