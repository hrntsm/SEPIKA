use super::*;
use sepika_core::{ids::*, model::*};

fn section(id: u32, name: &str) -> Section {
    Section::zero(SectionId(id), name.into())
}

fn member_model(place: usize, sections: Vec<Section>, reference: Option<u32>) -> Model {
    let mut model = Model {
        sections,
        ..Default::default()
    };
    let member = SecondaryMember {
        id: SecondaryMemberId(674),
        kind: if matches!(place, 2 | 4) {
            SecondaryMemberKind::Post
        } else {
            SecondaryMemberKind::Beam
        },
        section: reference.map(SectionId),
        ends: SecondaryMemberEnds::Detached([[0., 0., 0.], [1000., 0., 0.]]),
        ..Default::default()
    };
    for sec in &mut model.sections {
        if sec.frame_use.is_none() {
            sec.frame_use = Some(if place == 0 {
                FrameSectionUse::Girder
            } else {
                member.kind.section_use()
            });
        }
    }
    match place {
        0 => {
            model.nodes = (0..2)
                .map(|id| Node {
                    id: NodeId(id),
                    coord: [1000. * id as f64, 0., 0.],
                    restraint: Default::default(),
                    mass: None,
                    story: None,
                    support_spring: None,
                })
                .collect();
            model.elements.push(ElementData {
                id: ElemId(0),
                kind: ElementKind::Beam,
                nodes: vec![NodeId(0), NodeId(1)].into(),
                section: reference.map(SectionId),
                local_axis: LocalAxis {
                    ref_vector: [0., 0., 1.],
                },
                end_cond: [EndCondition::Fixed; 2],
                force_regime: ForceRegime::default(),
                rigid_zone: Default::default(),
                end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
                plastic_zone: None,
                spring: None,
            });
        }
        1 => {
            let mut region = FloorRegion::new(FloorRegionId(0), vec![]);
            region.secondary_beams.push(member);
            model.floor_regions.push(region);
        }
        2 => {
            let mut region = WallRegion::new(WallRegionId(0), vec![]);
            region.posts.push(member);
            model.wall_regions.push(region);
        }
        3 => model.unassigned_beams.push(member),
        4 => model.unassigned_posts.push(member),
        _ => unreachable!(),
    }
    model
}

fn correct_hash_file(path: &Path, model: &Model) {
    let bytes = rmp_serde::to_vec_named(model).unwrap();
    let manifest = Manifest {
        schema_version: CURRENT_SCHEMA_VERSION,
        units: "internal: N-mm-s".into(),
        created_by: "reference-contract-fixture".into(),
        entries: vec![crate::manifest::EntryHash {
            name: "model.msgpack".into(),
            sha256: sha256_of(&bytes),
        }],
    };
    let mut writer = zip::ZipWriter::new(std::fs::File::create(path).unwrap());
    let options = zip::write::FileOptions::<()>::default();
    for (name, data) in [
        ("manifest.json", serde_json::to_vec(&manifest).unwrap()),
        ("model.msgpack", bytes),
    ] {
        writer.start_file(name, options).unwrap();
        writer.write_all(&data).unwrap();
    }
    writer.finish().unwrap();
}

#[test]
fn ovika_rejects_missing_member_weight_targets_on_save_and_load() {
    let target = ElemId(8);
    for (label, reason, cfg) in [
        (
            "line-weight",
            "部材付加線重量 -> 部材 8",
            LoadCfg {
                extra_line_weight: vec![(target, 0.4)],
                ..Default::default()
            },
        ),
        (
            "finish-weight",
            "仕上げ面重量 -> 部材 8",
            LoadCfg {
                finish_area_weight: vec![(target, 0.002)],
                ..Default::default()
            },
        ),
        (
            "damper-weight",
            "ダンパー総重量 -> 部材 8",
            LoadCfg {
                dampers: vec![DamperSpec {
                    elem: target,
                    total_weight: 4000.0,
                }],
                ..Default::default()
            },
        ),
    ] {
        let mut model = member_model(0, vec![], None);
        model.load_cfg = Some(cfg);
        assert_rejected_preserving_input(&model, label, reason);
    }
}

#[test]
fn ovika_rejects_inconsistent_shape_area_and_preserves_supplied_area() {
    let shape = sepika_core::section_shape::SectionShape::SteelBox {
        height: 400.0,
        width: 400.0,
        thick: 16.0,
        horizontal_thick: 16.0,
        corner_r: Some(40.0),
    };
    let mut section = shape.to_section(SectionId(0), "BOX400".into());
    section.frame_use = Some(FrameSectionUse::Column);
    let mut model = Model {
        sections: vec![section.clone()],
        ..Default::default()
    };
    assert_roundtrip(&model, "consistent-rounded-box-area");

    model.sections[0].area = 24_576.0;
    let reason = "断面 0「BOX400」の A: 形状算定として記録された 24576 mm² が現在の形状の算定値";
    assert_rejected_preserving_input(&model, "stale-rounded-box-area", reason);

    model.sections[0].property_basis.area = PropertyBasis::Supplied;
    assert_roundtrip(&model, "supplied-rounded-box-area");

    model.sections[0] = section;
    model.sections[0].shape = None;
    assert_rejected_preserving_input(
        &model,
        "missing-shape-for-area",
        "断面 0「BOX400」の A: 形状が未設定",
    );
}

fn assert_rejected_preserving_input(model: &Model, label: &str, reason: &str) {
    let path = crate::test_util::test_tmp().join(format!("reference-{label}.ovika"));
    save_ovika(
        &path,
        &Model::default(),
        OvikaExtras {
            results: Some(b"old-results"),
            ..Default::default()
        },
    )
    .unwrap();
    let file = std::fs::read(&path).unwrap();
    let before = rmp_serde::to_vec_named(model).unwrap();
    let saved = save_ovika(&path, model, OvikaExtras::default());
    let raw = path.with_extension("raw.ovika");
    correct_hash_file(&raw, model);
    let bytes = std::fs::read(&raw).unwrap();
    let loaded = load_ovika(&raw);
    assert!(
        saved.is_err() && loaded.is_err(),
        "{label}: 保存拒否={}, 読込拒否={}",
        saved.is_err(),
        loaded.is_err()
    );
    let error = saved.unwrap_err().to_string();
    assert!(error.contains(reason), "{label}: {error}");
    assert_eq!(std::fs::read(&path).unwrap(), file, "{label}");
    let baseline = load_ovika(&path).unwrap();
    assert!(baseline.model.eq_ignoring_dofmap(&Model::default()));
    assert_eq!(baseline.results.as_deref(), Some(b"old-results".as_slice()));
    let error = loaded.err().unwrap().to_string();
    assert!(error.contains(reason), "{label}: {error}");
    assert_eq!(std::fs::read(&raw).unwrap(), bytes, "{label}");
    assert_eq!(rmp_serde::to_vec_named(model).unwrap(), before, "{label}");
    std::fs::remove_file(path).unwrap();
    std::fs::remove_file(raw).unwrap();
}

fn assert_roundtrip(model: &Model, label: &str) -> Model {
    let path = crate::test_util::test_tmp().join(format!("reference-{label}.ovika"));
    let before = rmp_serde::to_vec_named(model).unwrap();
    save_ovika(
        &path,
        model,
        OvikaExtras {
            studies: None,
            preparation: Some(b"preparation"),
            results: Some(b"results"),
            analysis_settings: Some(b"settings"),
        },
    )
    .unwrap();
    let contents = load_ovika(&path).unwrap();
    assert!(contents.model.eq_ignoring_dofmap(model), "{label}");
    assert_eq!(
        contents.preparation.as_deref(),
        Some(b"preparation".as_slice())
    );
    assert_eq!(contents.results.as_deref(), Some(b"results".as_slice()));
    assert_eq!(
        contents.analysis_settings.as_deref(),
        Some(b"settings".as_slice())
    );
    assert_eq!(rmp_serde::to_vec_named(model).unwrap(), before);
    std::fs::remove_file(path).unwrap();
    contents.model
}

#[test]
fn ovika_preserves_asymmetric_built_h_and_rolled_member_placement() {
    use sepika_core::section_shape::SectionShape;

    let sine = (6.0_f64.sqrt() - 2.0_f64.sqrt()) / 4.0;
    let cosine = (6.0_f64.sqrt() + 2.0_f64.sqrt()) / 4.0;
    let expected_axes = [[1.0, 0.0, 0.0], [0.0, -sine, cosine], [0.0, -cosine, -sine]];
    for (lower_width, lower_thick, area_mm2) in [
        (150.0, 10.0, 14_340.0),
        (150.0, 20.0, 15_720.0),
        (300.0, 10.0, 15_840.0),
    ] {
        let shape = SectionShape::SteelBuiltH {
            height: 600.0,
            upper_width: 300.0,
            upper_thick: 20.0,
            lower_width,
            lower_thick,
            web_thick: 12.0,
        };
        let mut section = shape.to_section(SectionId(0), "非対称組立H".into());
        section.frame_use = Some(FrameSectionUse::Girder);
        let mut model = member_model(0, vec![section], Some(0));
        model.nodes[0].coord = [0.0, 0.0, 3000.0];
        model.nodes[1].coord = [6000.0, 0.0, 3000.0];
        model.elements[0].end_offsets_mm = [[0.0, 0.0, -300.0]; 2];
        let (sin, cos) = 15.0_f64.to_radians().sin_cos();
        model.elements[0].local_axis.ref_vector = [0.0, -sin, cos];
        let saved = assert_roundtrip(&model, &format!("built-h-{lower_width}-{lower_thick}"));
        assert_eq!(saved.elements[0].section, Some(SectionId(0)));
        assert_eq!(saved.sections[0].area, area_mm2);
        let placement = saved
            .beam_placement(SupportMemberId::Primary(ElemId(0)))
            .unwrap();
        assert_eq!(placement.section_shape, shape);
        assert_eq!(
            placement.reference_ends,
            [[0.0, 0.0, 3000.0], [6000.0, 0.0, 3000.0]]
        );
        assert_eq!(
            placement.actual_ends,
            [[0.0, 0.0, 2700.0], [6000.0, 0.0, 2700.0]]
        );
        for (actual, expected) in placement.axes.into_iter().zip(expected_axes) {
            assert!(sepika_core::geom::vec3::dist(actual, expected) < 1e-12);
        }
    }
}

#[test]
fn ovika_preserves_steel_bar_and_lip_channel_shapes_and_member_assignments() {
    use sepika_core::section_shape::SectionShape;

    for (shape, area_mm2, label) in [
        (
            SectionShape::SteelFlatBar {
                width: 100.0,
                thick: 12.0,
            },
            1200.0,
            "flat-bar",
        ),
        (
            SectionShape::SteelRoundBar { dia: 32.0 },
            std::f64::consts::PI * 256.0,
            "round-bar",
        ),
        (
            SectionShape::SteelLipChannel {
                height: 150.0,
                width: 75.0,
                lip: 20.0,
                thick: 2.3,
            },
            760.84,
            "lip-channel",
        ),
    ] {
        let mut section = shape.to_section(SectionId(0), label.into());
        section.frame_use = Some(FrameSectionUse::Girder);
        let model = member_model(0, vec![section], Some(0));
        let saved = assert_roundtrip(&model, label);
        let member = saved.element(ElemId(0)).unwrap();
        assert_eq!(member.section, Some(SectionId(0)));
        let section = saved.element_section(member).unwrap();
        assert_eq!(section.shape, Some(shape));
        assert!((section.area - area_mm2).abs() < 1e-9);
    }
}

#[test]
fn all_member_locations_reject_noncanonical_section_references_and_keep_incomplete_models() {
    for place in 0..5 {
        for (name, sections, reference, accepted) in [
            ("canonical", vec![section(0, "正規")], Some(0), true),
            ("unset", vec![], None, true),
            (
                "out-of-range-existing",
                vec![section(7, "範囲外")],
                Some(7),
                false,
            ),
            ("missing", vec![section(0, "正規")], Some(7), false),
            (
                "mismatch",
                vec![section(1, "参照先"), section(9, "別断面")],
                Some(1),
                false,
            ),
            (
                "duplicate-canonical",
                vec![section(1, "先頭"), section(1, "添字一致")],
                Some(1),
                false,
            ),
            (
                "duplicate-fallback",
                vec![section(7, "先頭"), section(7, "後続")],
                Some(7),
                false,
            ),
        ] {
            let model = member_model(place, sections, reference);
            let label = format!("member-{place}-{name}");
            if accepted {
                assert!(model.validate_reference_ids().is_ok(), "{label}");
                assert_roundtrip(&model, &label);
            } else {
                assert_rejected_preserving_input(&model, &label, "Section");
            }
        }
    }
    let mut duplicate = member_model(1, vec![], None);
    duplicate.unassigned_posts.push(SecondaryMember {
        id: SecondaryMemberId(674),
        kind: SecondaryMemberKind::Post,
        ends: SecondaryMemberEnds::Detached([[0.; 3], [0., 0., 1000.]]),
        ..Default::default()
    });
    assert_rejected_preserving_input(&duplicate, "secondary-duplicate", "安定 ID が重複");
}

fn reference_model() -> Model {
    let mut model = member_model(0, vec![section(0, "直接入力")], Some(0));
    model.materials.push(Material {
        id: MaterialId(0),
        name: "材料".into(),
        category: MaterialCategory::Concrete,
        young: 23000.,
        poisson: 0.2,
        density: 2.4e-9,
        shear: None,
        fc: Some(24.0),
        fy: None,
        concrete_class: Default::default(),
        strength_factor: None,
    });
    model.stories.push(Story {
        id: StoryId(0),
        name: "階".into(),
        elevation: Some(0.),
        sl_offset_mm: Some(0.0),
        node_ids: vec![],
        seismic_weight: None,
        weight_override: None,
        structure: Default::default(),
        level_kind: Default::default(),
        dynamic_mass: None,
        standard_floor_load: None,
        column_finish_area_weight: 0.,
        fireproof: Default::default(),
        wall_weights: vec![],
    });
    model.floor_regions.push(FloorRegion::new(
        FloorRegionId(0),
        vec![NodeId(0), NodeId(1)],
    ));
    model
        .wall_regions
        .push(WallRegion::new(WallRegionId(0), vec![NodeId(0), NodeId(1)]));
    model.slabs.push(Slab {
        id: SlabId(0),
        shape: SlabShape::Enclosed,
        plate: SlabPlate::default(),
        reference_story: None,
        vertical_eccentricity_mm: None,
        tip_loads: vec![],
    });
    model.wall_plates.push(WallPlate {
        src_wall_detailing_confirmed: false,
        src_steel_plate: None,
        id: WallPlateId(0),
        shape: WallPlateShape::Enclosed,
        section: None,
        opening_area: 0.,
        opening_weight: 0.,
        openings: vec![],
        loads: vec![],
        slit: Default::default(),
        self_weight_shares: vec![],
        dl_support: None,
    });
    model.axes.push(AxisGroup {
        name: "通り".into(),
        kind: AxisGroupKind::Other,
        axes: vec![Axis {
            name: "1".into(),
            distance: None,
            nodes: vec![NodeId(0)],
            source: AxisSource::Manual,
        }],
    });
    model.sections[0].material = Some(MaterialId(0));
    model.sections[0].rebar_material = Some(MaterialId(0));
    model.sections[0].shear_rebar_material = Some(MaterialId(0));
    model.sections[0].steel_material = Some(MaterialId(0));
    model.floor_regions[0].slab_ids.push(SlabId(0));
    model.wall_regions[0].wall_plate_ids.push(WallPlateId(0));
    model.sections.push(Section {
        frame_use: Some(FrameSectionUse::Slab),
        ..section(1, "床")
    });
    model.sections.push(Section {
        frame_use: Some(FrameSectionUse::Wall),
        ..section(2, "壁")
    });
    model.slabs[0].plate.section = Some(SectionId(1));
    model.wall_plates[0].section = Some(SectionId(2));
    model.girder_groups.push(vec![ElemId(0)]);
    model
}

#[test]
fn indexed_ids_and_existing_reference_families_are_checked_before_persistence() {
    type Mutation = (&'static str, fn(&mut Model), &'static str);
    let mutations: &[Mutation] = &[
        ("node-id", |m| m.nodes[0].id = NodeId(7), "NodeId(7)"),
        (
            "element-id",
            |m| m.elements[0].id = ElemId(674),
            "ElemId(674)",
        ),
        (
            "section-id",
            |m| {
                m.elements[0].section = None;
                m.slabs[0].plate.section = None;
                m.wall_plates[0].section = None;
                m.sections[0].id = SectionId(7)
            },
            "SectionId(7)",
        ),
        (
            "material-id",
            |m| {
                m.sections[0].material = None;
                m.sections[0].rebar_material = None;
                m.sections[0].shear_rebar_material = None;
                m.sections[0].steel_material = None;
                m.materials[0].id = MaterialId(7);
            },
            "MaterialId(7)",
        ),
        ("story-id", |m| m.stories[0].id = StoryId(7), "StoryId(7)"),
        (
            "floor-id",
            |m| m.floor_regions[0].id = FloorRegionId(7),
            "FloorRegionId(7)",
        ),
        (
            "wall-id",
            |m| m.wall_regions[0].id = WallRegionId(7),
            "WallRegionId(7)",
        ),
        (
            "slab-id",
            |m| {
                m.floor_regions[0].slab_ids.clear();
                m.slabs[0].id = SlabId(7);
            },
            "SlabId(7)",
        ),
        (
            "plate-id",
            |m| m.wall_plates[0].id = WallPlateId(7),
            "WallPlateId(7)",
        ),
        (
            "element-node",
            |m| m.elements[0].nodes[1] = NodeId(7),
            "Elem 0 -> Node 7",
        ),
        (
            "material",
            |m| m.sections[0].material = Some(MaterialId(7)),
            "Section 0 -> Material 7",
        ),
        (
            "rebar-material",
            |m| m.sections[0].rebar_material = Some(MaterialId(7)),
            "Section 0 -> RebarMaterial 7",
        ),
        (
            "shear-material",
            |m| m.sections[0].shear_rebar_material = Some(MaterialId(7)),
            "Section 0 -> ShearRebarMaterial 7",
        ),
        (
            "steel-material",
            |m| m.sections[0].steel_material = Some(MaterialId(7)),
            "Section 0 -> SteelMaterial 7",
        ),
        (
            "axis-node",
            |m| m.axes[0].axes[0].nodes[0] = NodeId(7),
            "Axis 通り/1 -> Node 7",
        ),
        (
            "floor-node",
            |m| m.floor_regions[0].boundary[0] = NodeId(7),
            "FloorRegion 0 -> Node 7",
        ),
        (
            "wall-node",
            |m| m.wall_regions[0].boundary[0] = NodeId(7),
            "WallRegion 0 -> Node 7",
        ),
        (
            "floor-slab",
            |m| m.floor_regions[0].slab_ids.push(SlabId(7)),
            "FloorRegion 0 -> Slab 7",
        ),
        (
            "wall-plate",
            |m| m.wall_regions[0].wall_plate_ids.push(WallPlateId(7)),
            "WallRegion 0 -> WallPlate 7",
        ),
        (
            "slab-section",
            |m| m.slabs[0].plate.section = Some(SectionId(7)),
            "Slab 0 -> Section 7",
        ),
        (
            "plate-section",
            |m| m.wall_plates[0].section = Some(SectionId(7)),
            "WallPlate 0 -> Section 7",
        ),
        (
            "slab-node",
            |m| {
                m.slabs[0].shape = SlabShape::Attached {
                    anchor: RegionAnchor::Point(NodeId(7)),
                    extent: [1000.; 2],
                }
            },
            "Slab 0 -> Node 7",
        ),
        (
            "plate-node",
            |m| {
                m.wall_plates[0].shape = WallPlateShape::Attached {
                    anchor: RegionAnchor::FloorRegion {
                        nodes: [NodeId(0), NodeId(7)],
                    },
                    extent: None,
                }
            },
            "WallPlate 0 -> Node 7",
        ),
        (
            "girder-element",
            |m| m.girder_groups[0][0] = ElemId(7),
            "GirderGroup 0 -> Elem 7",
        ),
    ];
    let normal = reference_model();
    assert_roundtrip(&normal, "reference-families-normal");
    for (label, mutate, reason) in mutations {
        let mut model = normal.clone();
        mutate(&mut model);
        assert_rejected_preserving_input(&model, label, reason);
    }
}

#[test]
fn built_box_ovika_roundtrip_keeps_both_thicknesses_pending_properties_and_references() {
    use sepika_core::section_shape::SectionShape;
    for cft in [false, true] {
        let shape = if cft {
            SectionShape::CftBox {
                height: 300.0,
                width: 200.0,
                thick: 9.0,
                horizontal_thick: 12.0,
                corner_r: Some(0.0),
            }
        } else {
            SectionShape::SteelBox {
                height: 300.0,
                width: 200.0,
                thick: 9.0,
                horizontal_thick: 12.0,
                corner_r: Some(0.0),
            }
        };
        for place in 0..if cft { 1 } else { 5 } {
            let mut s = shape.input_section(SectionId(0), "異厚BOX".into()).unwrap();
            s.frame_use = match place {
                0 => Some(FrameSectionUse::Column),
                2 | 4 => Some(FrameSectionUse::Post),
                _ => Some(FrameSectionUse::Beam),
            };
            let mut model = member_model(place, vec![s, section(1, "別断面")], Some(0));
            model.visit_section_ids(|id| id.0 = 1 - id.0);
            model.sections.reverse();
            assert_eq!(
                model.sections[1].shape.as_ref().unwrap().box_thicknesses(),
                Some((9.0, 12.0))
            );
            assert_roundtrip(&model, &format!("built-box-{cft}-{place}"));
            assert_eq!(
                (
                    model.sections[1].area,
                    model.sections[1].iy,
                    model.sections[1].iz
                ),
                (9768.0, 131127264.0, 61342936.0)
            );
        }
    }
}

#[test]
fn misc889_ovika_rejects_invalid_n_without_replacing_saved_model() {
    let path = crate::test_util::test_tmp().join("misc889-n.ovika");
    let mut model = Model::default();
    for n in [None, Some(1.0), Some(2.0)] {
        model.stress_cfg.misc_wall_n = n;
        save_ovika(&path, &model, OvikaExtras::default()).unwrap();
        assert_eq!(load_ovika(&path).unwrap().model.stress_cfg.misc_wall_n, n);
    }
    let saved = std::fs::read(&path).unwrap();
    for n in [0.5, 0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        model.stress_cfg.misc_wall_n = Some(n);
        assert!(save_ovika(&path, &model, OvikaExtras::default())
            .unwrap_err()
            .to_string()
            .contains("係数n"));
        assert_eq!(std::fs::read(&path).unwrap(), saved);
        assert_eq!(model.stress_cfg.misc_wall_n.unwrap().to_bits(), n.to_bits());
    }
    let mut old_model = serde_json::to_value(Model::default()).unwrap();
    old_model["stress_cfg"]["misc_wall_n"] = 0.5.into();
    let bytes = rmp_serde::to_vec_named(&old_model).unwrap();
    let manifest = Manifest {
        schema_version: CURRENT_SCHEMA_VERSION,
        units: "internal: N-mm-s".into(),
        created_by: "misc889-fixture".into(),
        entries: vec![crate::manifest::EntryHash {
            name: "model.msgpack".into(),
            sha256: sha256_of(&bytes),
        }],
    };
    let mut writer = zip::ZipWriter::new(std::fs::File::create(&path).unwrap());
    let options = zip::write::FileOptions::<()>::default();
    for (name, data) in [
        ("manifest.json", serde_json::to_vec(&manifest).unwrap()),
        ("model.msgpack", bytes),
    ] {
        writer.start_file(name, options).unwrap();
        writer.write_all(&data).unwrap();
    }
    writer.finish().unwrap();
    let old_file = std::fs::read(&path).unwrap();
    assert!(load_ovika(&path)
        .err()
        .unwrap()
        .to_string()
        .contains("係数n"));
    assert_eq!(std::fs::read(&path).unwrap(), old_file);
}
