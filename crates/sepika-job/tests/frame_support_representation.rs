#[path = "../../sepika-core/tests/support/frame_support_model.rs"]
mod fixture;
use sepika_core::model::*;
use sepika_job::{prepare::prepare_model_for_analysis, settings::AnalysisSettings};

fn resultant(model: &Model, nodal: &[NodalLoad], member: &[MemberLoad]) -> [f64; 4] {
    let mut sum = [0.; 4];
    for load in nodal {
        let point = model.node(load.node).unwrap().coord;
        let force = -load.values[2];
        sum[0] += force;
        for k in 0..3 {
            sum[k + 1] += force * point[k];
        }
    }
    for load in member {
        assert_eq!(load.dir, [0., 0., -1.]);
        let element = model.element(load.elem).unwrap();
        let start = model.node(element.nodes[0]).unwrap().coord;
        let end = model.node(element.nodes[1]).unwrap().coord;
        let length = model.member_length(element);
        let (force, first) = match load.kind {
            MemberLoadKind::Point { a, p } => (p, p * a),
            MemberLoadKind::Distributed { a, b, w1, w2 } => {
                let total = (b - a) * (w1 + w2) / 2.;
                (total, a * total + (b - a).powi(2) * (w1 + 2. * w2) / 6.)
            }
        };
        sum[0] += force;
        for k in 0..3 {
            sum[k + 1] += force * start[k] + first * (end[k] - start[k]) / length;
        }
    }
    sum
}

fn set_plate_section(model: &mut Model, wall: bool) {
    let plate_id = sepika_core::ids::SectionId(model.sections.len() as u32);
    let shape = if wall {
        sepika_core::section_shape::SectionShape::RcWall {
            thickness: 100.,
            bars: {
                use sepika_core::section_shape::{StandardRebar, WallBar, WallBars};
                WallBars::both(WallBar::single(StandardRebar::D10, 356.65))
            },
        }
    } else {
        sepika_core::section_shape::SectionShape::RcSlab { thickness: 100. }
    };
    let mut section = shape.to_section(plate_id, "100mm版".into());
    section.frame_use = Some(if wall {
        FrameSectionUse::Wall
    } else {
        FrameSectionUse::Slab
    });
    let mut plate_material = model.materials[0].clone();
    plate_material.id = sepika_core::ids::MaterialId(1);
    plate_material.name = "板材".into();
    plate_material.density = 7.85e-9;
    if wall {
        plate_material.category = MaterialCategory::Concrete;
        plate_material.young = 23_000.0;
        plate_material.poisson = 0.2;
        plate_material.density =
            sepika_core::units::to_internal::mass_density_from_unit_weight_kn_m3(24.0);
        plate_material.fc = Some(24.0);
        plate_material.fy = None;
    }
    model.materials.push(plate_material);
    section.material = Some(sepika_core::ids::MaterialId(1));
    section.shape = None;
    section.property_basis.area = sepika_core::model::PropertyBasis::Supplied;
    model.sections.push(section);
    if wall {
        for plate in &mut model.wall_plates {
            plate.section = Some(plate_id);
            // 壁の躯体 2.40 と既存仕上げ 2.50 に加え、合計 10.35 kN/m² とする。
            plate.loads.push(AreaLoad {
                kind: "付加仕上げ".into(),
                value: 0.00545,
            });
        }
    } else {
        model.stories.push(Story::new(
            sepika_core::ids::StoryId(0),
            "基準階".into(),
            Some(0.),
            Some(0.),
        ));
        model.stories.push(sepika_core::model::Story::new(
            sepika_core::ids::StoryId(1),
            "上階".into(),
            Some(3000.),
            Some(0.),
        ));
        for slab in &mut model.slabs {
            slab.reference_story = Some(sepika_core::ids::StoryId(0));
            slab.vertical_eccentricity_mm = Some(0.);
            slab.plate.section = Some(plate_id);
        }
    }
}

#[test]
fn 版荷重の合力と一次モーメントは準備で変わらない() {
    for wall in [false, true] {
        let mut model = fixture::with_plate(wall, [ElementKind::Beam; 4]);
        fixture::assert_geometry(&model, wall);
        set_plate_section(&mut model, wall);
        let before = (
            model.floor_assignment_regions.clone(),
            model.wall_assignment_regions.clone(),
        );
        let direct = if wall {
            sepika_load::wall_plate_load::distribute_enclosed_wall_plates(&model)
                .unwrap()
                .primary
        } else {
            sepika_load::slab_load::slab_beam_loads_with(
                &model,
                |_| 0.01035,
                false,
                &sepika_load::slab_load::beam_elem_map(&model),
            )
            .unwrap()
        };
        let (nodal, member) = sepika_load::slab_load::slab_load_case_content(&model, &direct);
        let expected = if wall {
            [124_200., 248_400_000., 0., 0.]
        } else {
            [165_600., 331_200_000., 331_200_000., 0.]
        };
        for (actual, expected) in resultant(&model, &nodal, &member).into_iter().zip(expected) {
            assert!(
                (actual - expected).abs() < 1e-6,
                "wall={wall}: {actual} != {expected}"
            );
        }
        prepare_model_for_analysis(&mut model, &AnalysisSettings::default(), None).unwrap();
        model.validate_member_load_extents().unwrap();
        fixture::assert_geometry(&model, wall);
        assert_eq!(
            (
                model.floor_assignment_regions.clone(),
                model.wall_assignment_regions.clone()
            ),
            before
        );
        let dl = model
            .load_cases
            .iter()
            .find(|case| case.name == DL_CASE_NAME)
            .unwrap();
        for (actual, expected) in resultant(&model, &dl.nodal, &dl.member)
            .into_iter()
            .zip(expected)
        {
            assert!(
                (actual - expected).abs() < 1e-6,
                "準備 wall={wall}: {actual} != {expected}"
            );
        }
    }
}

#[test]
fn 中間アンカーの両端支持二次材と二分割版は準備後も支持と荷重を保持する() {
    use sepika_core::ids::*;
    for wall in [false, true] {
        let mut model = fixture::with_plate(wall, [ElementKind::Beam; 4]);
        let mut slabs = model.slabs.clone();
        let mut walls = model.wall_plates.clone();
        model.slabs.clear();
        model.wall_plates.clear();
        for region in &mut model.floor_assignment_regions.regions {
            region.assignment = PlateAssignment::Unset;
        }
        for region in &mut model.wall_assignment_regions.regions {
            region.assignment = PlateAssignment::Unset;
        }
        let anchors = [
            SecondaryMemberAnchor {
                support: SupportMemberId::Primary(ElemId(0)),
                position: 0.5,
            },
            SecondaryMemberAnchor {
                support: SupportMemberId::Primary(ElemId(2)),
                position: 0.5,
            },
        ];
        let mut section = model.sections[usize::from(wall)].clone();
        let kind = if wall {
            SecondaryMemberKind::Post
        } else {
            SecondaryMemberKind::Beam
        };
        section.id = SectionId(model.sections.len() as u32);
        section.name = kind.section_use().label().into();
        section.frame_use = Some(kind.section_use());
        if kind == SecondaryMemberKind::Beam {
            model.secondary_beam_bolts.insert(
                section.name.clone(),
                sepika_core::model::SecondaryBeamBoltConnection {
                    count: 2,
                    ..Default::default()
                },
            );
        }
        let section_id = section.id;
        model.sections.push(section);
        let sm = SecondaryMember {
            id: SecondaryMemberId(0),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            kind,
            ends: SecondaryMemberEnds::Supported(anchors),
            gravity_end_shares: wall.then_some([0.5, 0.5]),
            section: Some(section_id),
            ..Default::default()
        };
        if wall {
            model.unassigned_posts.push(sm);
        } else {
            model.unassigned_beams.push(sm);
        }
        model.rebuild_assignment_regions().unwrap();
        if wall {
            let mut second = walls[0].clone();
            second.id = WallPlateId(1);
            walls.push(second);
            model.wall_plates = walls;
            for (i, region) in model.wall_assignment_regions.regions.iter_mut().enumerate() {
                region.assignment = PlateAssignment::Plate(WallPlateId(i as u32));
            }
        } else {
            let mut second = slabs[0].clone();
            second.id = SlabId(1);
            slabs.push(second);
            model.slabs = slabs;
            for (i, region) in model
                .floor_assignment_regions
                .regions
                .iter_mut()
                .enumerate()
            {
                region.assignment = PlateAssignment::Plate(SlabId(i as u32));
            }
        }
        set_plate_section(&mut model, wall);
        let before = (
            model.floor_assignment_regions.clone(),
            model.wall_assignment_regions.clone(),
        );
        prepare_model_for_analysis(&mut model, &AnalysisSettings::default(), None).unwrap();
        model.validate_member_load_extents().unwrap();
        assert_eq!(
            model.secondary_member(SecondaryMemberId(0)).unwrap().ends,
            SecondaryMemberEnds::Supported(anchors)
        );
        assert_eq!(
            (
                model.floor_assignment_regions.clone(),
                model.wall_assignment_regions.clone()
            ),
            before
        );
        assert_eq!(
            if wall {
                model.wall_assignment_regions.regions.len()
            } else {
                model.floor_assignment_regions.regions.len()
            },
            2
        );
        let dl = model
            .load_cases
            .iter()
            .find(|case| case.name == DL_CASE_NAME)
            .unwrap();
        let expected = if wall {
            [124_200., 248_400_000., 0., 0.]
        } else {
            [165_600., 331_200_000., 331_200_000., 0.]
        };
        for (actual, expected) in resultant(&model, &dl.nodal, &dl.member)
            .into_iter()
            .zip(expected)
        {
            assert!(
                (actual - expected).abs() < 1e-6,
                "wall={wall}: {actual} != {expected}"
            );
        }
    }
}
