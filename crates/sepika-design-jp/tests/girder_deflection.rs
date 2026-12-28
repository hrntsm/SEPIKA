use approx::assert_abs_diff_eq;
use sepika_core::dof::{Dof, Dof6Mask};
use sepika_core::ids::{
    ElemId, FloorPlateAssignmentRegionId, LoadCaseId, MaterialId, NodeId, SecondaryMemberId,
    SectionId, SlabId, StoryId,
};
use sepika_core::model::{
    DistributionMethod, EndCondition, FloorPlateAssignmentRegion, FrameSectionUse, LoadCombination,
    MaterialCategory, MemberLoad, MemberLoadKind, Model, NodalLoad, OneWayDir, PlateAssignment,
    SecondaryMember, SecondaryMemberAnchor, SecondaryMemberEnds, Slab, SlabPlate, Story,
    SupportBoundary, SupportMemberId,
};
use sepika_core::section_shape::{
    RcRectColumnRebar, RebarSize, RectColumnHoop, SectionShape, StandardRebar,
};
use sepika_design_jp::design_load::MemberLoadSource;
use sepika_design_jp::{
    run_member_design_checks, CheckKind, CheckOutcome, LoadTerm, MemberDesignCheckOptions,
    MemberDesignCheckReport,
};
use sepika_solver::statics::{analysis::Analysis, linear::linear_static_once};

#[path = "fixtures/signed_beam_gravity_model.rs"]
mod fixture;

const TERMS: [(LoadCaseId, f64); 1] = [(LoadCaseId(0), 1.0)];

fn girder(steel: bool, fixed: bool, m_i_knm: f64, m_j_knm: f64) -> Model {
    let mut model = fixture::model();
    model.load_cases.truncate(1);
    model.combinations.clear();
    model.load_cases[0].member = vec![MemberLoad::full_length_uniform(
        ElemId(0),
        [0.0, 0.0, -1.0],
        6000.0,
        15.0,
    )];
    model.load_cases[0].nodal = vec![
        NodalLoad::manual(NodeId(0), [0.0, 0.0, 0.0, 0.0, m_i_knm * 1e6, 0.0]),
        NodalLoad::manual(NodeId(1), [0.0, 0.0, 0.0, 0.0, -m_j_knm * 1e6, 0.0]),
    ];
    for node in &mut model.nodes {
        node.restraint = Dof6Mask::FIXED;
        if !fixed {
            node.restraint.set_free(Dof::Ry);
        }
    }
    model.elements[0].rigid_zone.face_i = Some(0.0);
    model.elements[0].rigid_zone.face_j = Some(0.0);

    if steel {
        let material = &mut model.materials[0];
        material.name = "SN400B".into();
        material.category = MaterialCategory::Steel;
        material.young = 205_000.0;
        material.poisson = 0.3;
        material.fc = None;
        material.fy = Some(235.0);
        let mut section = SectionShape::SteelH {
            height: 500.0,
            width: 300.0,
            web_thick: 12.0,
            flange_thick: 20.0,
            root_r: Some(0.0),
        }
        .to_section(SectionId(0), "鋼梁".into());
        section.frame_use = Some(FrameSectionUse::Girder);
        section.material = Some(MaterialId(0));
        model.sections[0] = section;
    } else if let Some(SectionShape::RcBeamRect { rebar, .. }) = &mut model.sections[0].shape {
        rebar.top = vec![4];
        rebar.bottom = vec![4];
        rebar.cover = 37.;
        rebar.main_dia = RebarSize::Standard(StandardRebar::D22);
        rebar.stirrup.dia = RebarSize::Standard(StandardRebar::D10);
    }
    model
}

fn analyze(
    model: &Model,
    term: LoadTerm,
    terms: Option<&[(LoadCaseId, f64)]>,
) -> MemberDesignCheckReport {
    let solved = linear_static_once(model, LoadCaseId(0)).unwrap();
    run_member_design_checks(
        model,
        &solved.member_forces,
        &solved.panel_moments,
        &MemberDesignCheckOptions {
            term,
            load: terms.map_or(
                MemberLoadSource::RecordedSteelBeam(&TERMS),
                MemberLoadSource::Saved,
            ),
            ..Default::default()
        },
    )
    .unwrap()
}

fn floor_girder(mut model: Model) -> Model {
    let mut cross_section = model.sections[0].clone();
    cross_section.id = SectionId(1);
    cross_section.frame_use = Some(FrameSectionUse::Beam);
    model.sections.push(cross_section);
    let mut floor =
        SectionShape::RcSlab { thickness: 150.0 }.to_section(SectionId(2), "床板".into());
    floor.frame_use = Some(FrameSectionUse::Slab);
    floor.material = Some(MaterialId(0));
    model.sections.push(floor);

    let mut far = model.elements[0].clone();
    far.id = ElemId(1);
    far.nodes = [NodeId(2), NodeId(3)].into_iter().collect();
    model.elements.push(far);
    for index in 0..2 {
        let mut node = model.nodes[index].clone();
        node.coord[1] += 1500.0;
        node.id = NodeId(index as u32 + 2);
        node.restraint = Dof6Mask::FIXED;
        model.nodes.push(node);
    }
    let near = SupportMemberId::Primary(ElemId(0));
    let far = SupportMemberId::Primary(ElemId(1));
    for (index, position) in [0.0, 1.0].into_iter().enumerate() {
        model.unassigned_beams.push(SecondaryMember {
            id: SecondaryMemberId(index as u32),
            ends: SecondaryMemberEnds::Supported(
                [near, far].map(|support| SecondaryMemberAnchor { support, position }),
            ),
            section: Some(SectionId(1)),
            ..Default::default()
        });
    }
    model.stories.push(Story::new(
        StoryId(0),
        "基礎".into(),
        Some(-3000.0),
        Some(0.0),
    ));
    model.stories.push(Story::new(
        StoryId(1),
        "RF".into(),
        Some(300.0),
        Some(-300.0),
    ));
    model.slabs.push(Slab {
        id: SlabId(0),
        plate: SlabPlate {
            section: Some(SectionId(2)),
            method: DistributionMethod::OneWay,
            one_way: Some(OneWayDir::Y),
            ..Default::default()
        },
        reference_story: Some(StoryId(1)),
        vertical_eccentricity_mm: Some(0.0),
    });
    model
        .floor_assignment_regions
        .regions
        .push(FloorPlateAssignmentRegion {
            id: FloorPlateAssignmentRegionId(0),
            boundary: [
                (near, [0.0, 1.0]),
                (SupportMemberId::Secondary(SecondaryMemberId(1)), [0.0, 1.0]),
                (far, [1.0, 0.0]),
                (SupportMemberId::Secondary(SecondaryMemberId(0)), [1.0, 0.0]),
            ]
            .into_iter()
            .map(|(support, span)| SupportBoundary { support, span })
            .collect(),
            assignment: PlateAssignment::Plate(SlabId(0)),
        });
    let mut live = fixture::model().load_cases.remove(1);
    live.name = "架構用積載".into();
    live.member.clear();
    model.load_cases.push(live);
    model.combinations.push(LoadCombination {
        id: sepika_core::ids::LoadCombinationId(0),
        display_only: false,
        name: "常時".into(),
        terms: vec![(LoadCaseId(0), 1.0), (LoadCaseId(1), 1.0)],
    });
    model
}

fn analyze_long_combination(model: &Model) -> MemberDesignCheckReport {
    let solved = linear_static_once(model, LoadCaseId(0)).unwrap();
    let combination = &model.combinations[0];
    assert!(model.load_cases[1].member.is_empty() && model.load_cases[1].nodal.is_empty());
    sepika_design_jp::run_member_design_checks_from_saved_response(
        model,
        &solved.member_forces,
        &solved.panel_moments,
        &MemberDesignCheckOptions {
            term: LoadTerm::Long,
            rc_deflection_combination: Some(combination.id),
            load: MemberLoadSource::Saved(&combination.terms),
            ..Default::default()
        },
    )
    .unwrap()
}

fn beam_deflection(report: &MemberDesignCheckReport) -> Option<&sepika_design_jp::CheckComponent> {
    report
        .member_checks
        .iter()
        .filter(|(id, _, _)| *id == ElemId(0))
        .find_map(|(_, _, outcome)| {
            let CheckOutcome::Checked(result) = outcome else {
                return None;
            };
            result
                .components
                .iter()
                .find(|component| component.kind == CheckKind::Deflection)
        })
}

#[test]
fn 解析で片側取付きを指定した単純梁の長期たわみも実断面で評価する() {
    use sepika_core::model::{GirderSlabSetting, SlabAttachment};
    let mut model = floor_girder(girder(false, false, 0., 0.));
    for bending_factor in [None, Some(1.25)] {
        model.girder_slabs = vec![GirderSlabSetting {
            bending_factor,
            elem: ElemId(0),
            sides: Some(SlabAttachment::OneSide),
            perimeter: Default::default(),
        }];
        let report = analyze_long_combination(&model);
        let deflection = beam_deflection(&report).unwrap_or_else(|| panic!("{report:?}"));
        assert_abs_diff_eq!(deflection.ratio, 1.416219310653579 / 3., epsilon = 1e-10);
    }
}

#[test]
fn supported_rc_girder_uses_flanged_inertia_without_pour_input() {
    // 有効幅456 mm・厚さ150 mmの片側床板を加えた I=8037489130.43 mm⁴。
    // 等分布荷重の曲げ項は単純支持で5wL⁴/(384EI)、両端固定でwL⁴/(384EI)。せん断項はwL²/(8GA)。
    for (fixed, delta) in [(false, 1.416219310653579), (true, 0.3208090795220202)] {
        let mut model = floor_girder(girder(false, fixed, 0.0, 0.0));
        model.slabs[0].plate.top_reinforcement = None;
        let report = analyze_long_combination(&model);
        let deflection = beam_deflection(&report).unwrap_or_else(|| panic!("{report:?}"));
        assert_abs_diff_eq!(deflection.ratio, delta / 3.0, epsilon = 1e-10);
        assert!(
            deflection
                .detail
                .contains(&format!("δ={delta:.6} mm, v=+{delta:.6}")),
            "{}",
            deflection.detail
        );
        assert!(
            deflection.detail.contains("x=3000.000 mm"),
            "{deflection:?}"
        );
    }
}

#[test]
fn rc_girder_combines_bending_and_shear_on_each_side_of_a_point_load() {
    let mut model = floor_girder(girder(false, false, 0.0, 0.0));
    model.load_cases[0].member = vec![fixture::point(3000.0, 45000.0)];
    let report = analyze_long_combination(&model);
    let deflection = beam_deflection(&report).unwrap_or_else(|| panic!("{report:?}"));
    // 中央集中荷重 PL³/(48EI) + PL/(4GA)。
    assert_abs_diff_eq!(deflection.ratio, 1.1423667528706893 / 3.0, epsilon = 1e-10);
    assert!(deflection.detail.contains("x=3000.000 mm"));
}

#[test]
fn rc_cantilever_uses_the_confirmed_fixed_end_on_either_side() {
    for (fixed, position) in [(0, "x=6000.000 mm"), (1, "x=0.000 mm")] {
        let mut model = floor_girder(girder(false, false, 0.0, 0.0));
        model.nodes[fixed].restraint = Dof6Mask::FIXED;
        model.nodes[1 - fixed].restraint = Dof6Mask::FREE;
        let report = analyze_long_combination(&model);
        let deflection = beam_deflection(&report).unwrap_or_else(|| panic!("{report:?}"));
        // 等分布荷重 wL⁴/(8EI) + wL²/(2GA)。
        assert_abs_diff_eq!(deflection.ratio, 13.332748860535226 / 3.0, epsilon = 1e-10);
        assert!(deflection.detail.contains(position), "{deflection:?}");
    }
}

fn add_rc_columns(model: &mut Model, size_mm: f64) {
    let section = SectionId(model.sections.len() as u32);
    let mut column_section = SectionShape::RcColumnRect {
        b: size_mm,
        d: size_mm,
        rebar: RcRectColumnRebar {
            main_dia: RebarSize::Standard(StandardRebar::D22),
            x: vec![3],
            y: vec![3],
            cover: 40.0,
            hoop: RectColumnHoop {
                dia: RebarSize::Standard(StandardRebar::D10),
                pitch: 100.0,
                legs_x: 2,
                legs_y: 2,
            },
        },
    }
    .to_section(section, "RC柱".into());
    column_section.material = Some(MaterialId(0));
    column_section.rebar_material = Some(MaterialId(1));
    column_section.shear_rebar_material = Some(MaterialId(1));
    column_section.frame_use = Some(FrameSectionUse::Column);
    model.sections.push(column_section);
    let beam = model.elements[0].clone();
    for top in [NodeId(0), NodeId(1)] {
        let mut base = model.nodes[top.index()].clone();
        base.id = NodeId(model.nodes.len() as u32);
        base.coord[2] = -3000.0;
        base.restraint = Dof6Mask::FIXED;
        let mut column = beam.clone();
        column.id = ElemId(model.elements.len() as u32);
        column.section = Some(section);
        column.nodes = [base.id, top].into_iter().collect();
        column.local_axis.ref_vector = [0.0, 1.0, 0.0];
        model.nodes[top.index()].restraint.set_free(Dof::Uz);
        model.nodes.push(base);
        model.elements.push(column);
    }
}

#[test]
fn rc_girder_uses_the_confirmed_bending_span_for_deflection_and_exemption() {
    let mut model = floor_girder(girder(false, true, 0.0, 0.0));
    model.nodes[1].coord[0] = 8000.0;
    model.nodes[3].coord[0] = 8000.0;
    add_rc_columns(&mut model, 2000.0);
    for node in &mut model.nodes[..2] {
        node.restraint = Dof6Mask::FIXED;
    }
    model.stress_cfg.consider_rigid_zones = true;
    let zone = &mut model.elements[0].rigid_zone;
    zone.face_i = Some(1000.0);
    zone.face_j = Some(1000.0);
    zone.length_i = 1000.0;
    zone.length_j = 1000.0;
    model.load_cases[0].member = vec![MemberLoad::manual(
        ElemId(0),
        [0.0, 0.0, -1.0],
        MemberLoadKind::Distributed {
            a: 1000.0,
            b: 7000.0,
            w1: 15.0,
            w2: 15.0,
        },
    )];
    let report = analyze_long_combination(&model);
    let deflection = beam_deflection(&report).unwrap_or_else(|| panic!("{report:?}"));
    // 8 m材軸に対する床協力幅492 mm、I=8188109042.55 mm⁴。可撓長6 mの両端固定たわみ。
    assert_abs_diff_eq!(deflection.ratio, 0.3157715735518018 / 3.0, epsilon = 1e-10);
    assert!(
        deflection.detail.contains("x=4000.000 mm") && deflection.detail.contains("L=6000.000 mm")
    );

    for index in [1, 3, 5] {
        model.nodes[index].coord[0] = 7500.0;
    }
    let report = analyze_long_combination(&model);
    assert!(beam_deflection(&report).is_none());
    assert!(report.member_checks.iter().any(|(id, _, outcome)| {
        *id == ElemId(0) && matches!(outcome,
            CheckOutcome::Checked(result) if result.detail.contains("省略可") && result.detail.contains("L=5500.000 mm"))
    }), "{report:?}");
}

#[test]
fn 両端支持の要否は剛域ゼロでも内法を使い剛域が内法に入るときだけたわみ量を保留する() {
    let mut model = floor_girder(girder(false, false, 0.0, 0.0));
    add_rc_columns(&mut model, 600.0);
    model.stress_cfg.consider_rigid_zones = false;
    model.elements[0].end_cond = [EndCondition::Pinned; 2];
    let zone = &mut model.elements[0].rigid_zone;
    zone.face_i = Some(300.0);
    zone.face_j = Some(300.0);
    zone.length_i = 150.0;
    zone.length_j = 150.0;

    let report = analyze_long_combination(&model);
    assert!(beam_deflection(&report).is_none());
    assert!(report.member_checks.iter().any(|(id, _, outcome)| {
        *id == ElemId(0) && matches!(outcome,
            CheckOutcome::Checked(result) if result.detail.contains("省略可") && result.detail.contains("L=5400.000 mm"))
    }), "{report:?}");
    model.stress_cfg.consider_rigid_zones = true;
    for index in [1, 3, 5] {
        model.nodes[index].coord[0] = 6700.0;
    }
    let zone = &mut model.elements[0].rigid_zone;
    zone.face_i = Some(400.0);
    zone.face_j = Some(400.0);
    zone.length_i = 400.0;
    zone.length_j = 400.0;
    let report = analyze_long_combination(&model);
    assert!(beam_deflection(&report).is_none());
    assert!(
        report
            .member_checks
            .iter()
            .any(|(id, _, outcome)| *id == ElemId(0)
                && matches!(outcome, CheckOutcome::Skipped { reason }
            if reason.contains("長期たわみ計算が必要") && reason.contains("内法") && reason.contains("剛域が含まれます"))),
        "{report:?}"
    );
}

#[test]
fn 柱芯間6600で内法6000の単純梁は剛域ゼロで両柱面を結ぶ弦からのたわみを算定する() {
    let mut model = floor_girder_loaded_only_through_secondary_beams([0.25, 0.75]);
    for index in [1, 3] {
        model.nodes[index].coord[0] = 6600.;
    }
    add_rc_columns(&mut model, 600.);
    model.elements[0].end_cond = [EndCondition::Pinned; 2];
    model.stress_cfg.consider_rigid_zones = false;
    model.load_cases[0].member = vec![MemberLoad::full_length_uniform(
        ElemId(0),
        [0., 0., -1.],
        6600.,
        15.,
    )];
    // 単純支持の等分布荷重解（曲げ＋せん断）で中央3.040716848 mm、柱面0.442129891 mm。
    let report = analyze_long_combination(&model);
    let deflection = beam_deflection(&report).unwrap_or_else(|| panic!("{report:?}"));
    assert_abs_diff_eq!(deflection.ratio, 2.598586956521739 / 3.0, epsilon = 1e-10);
    assert!(deflection.detail.contains("L=6000.000 mm"));
    assert!(deflection.detail.contains("x=3300.000 mm"));
}

#[test]
fn 上下柱の幅や登録順と材端の向きによらず下柱で長期たわみの内法を決める() {
    use sepika_core::adjacency::NodeAdjacency;
    use sepika_core::face_distance::{girder_clear_span_faces, girder_column_faces};
    for (lower_mm, upper_mm, expected_mm) in
        [(600., 1000., [300., 6300.]), (1000., 600., [500., 6100.])]
    {
        let mut model = floor_girder_loaded_only_through_secondary_beams([0.25, 0.75]);
        for index in [1, 3] {
            model.nodes[index].coord[0] = 6600.;
        }
        add_rc_columns(&mut model, upper_mm);
        for index in [4, 5] {
            model.nodes[index].coord[2] = 3000.;
        }
        add_rc_columns(&mut model, lower_mm);
        model.elements[4].nodes.reverse();
        model.elements[0].end_cond = [EndCondition::Pinned; 2];
        model.stress_cfg.consider_rigid_zones = false;
        model.load_cases[0].member = vec![MemberLoad::full_length_uniform(
            ElemId(0),
            [0., 0., -1.],
            6600.,
            15.,
        )];
        let adjacency = NodeAdjacency::primary_frame(&model);
        let faces = |model: &Model| {
            girder_clear_span_faces(model, &model.elements[0], &adjacency)
                .unwrap()
                .map(Result::unwrap)
        };
        let ends = faces(&model);
        assert_eq!(ends[0].face.columns, [ElemId(4)]);
        assert_eq!(ends[1].face.columns, [ElemId(5)]);
        assert!(ends.iter().all(|f| !f.extended));
        assert_eq!(ends.map(|f| f.face.position_mm), expected_mm);
        assert!(girder_column_faces(&model, &model.elements[0], &adjacency)
            .unwrap()
            .iter()
            .all(Result::is_err));
        let report = analyze_long_combination(&model);
        if lower_mm == 600. {
            let component = beam_deflection(&report).unwrap_or_else(|| panic!("{report:?}"));
            assert!(component.detail.contains("L=6000.000 mm"));
            assert_abs_diff_eq!(component.ratio, 2.598586956521739 / 3., epsilon = 1e-10);
        } else {
            assert!(beam_deflection(&report).is_none());
            assert!(
                report.member_checks.iter().any(|(id, _, outcome)| {
                    let detail = match outcome {
                        CheckOutcome::Checked(result) => &result.detail,
                        CheckOutcome::Skipped { reason } => reason,
                    };
                    *id == ElemId(0)
                        && detail.contains("省略可")
                        && detail.contains("L=5600.000 mm")
                }),
                "{report:?}"
            );
        }
        model.elements[0].end_offsets_mm = [[0., 0., 100.]; 2];
        let ends = faces(&model);
        assert!(ends.iter().all(|f| f.extended));
        assert_eq!(ends.map(|f| f.face.position_mm), expected_mm);
        model.elements[0].end_offsets_mm = [[0., 0., 0.]; 2];
        model.nodes[4].coord[2] = -3000.;
        assert!(
            girder_clear_span_faces(&model, &model.elements[0], &adjacency).unwrap()[0].is_err()
        );
    }
}

#[test]
fn 基礎梁の内法だけは鉛直柱を下へ延長し実柱面の検定位置は作らない() {
    use sepika_core::adjacency::NodeAdjacency;
    use sepika_core::face_distance::{girder_clear_span_faces, girder_column_faces};
    let mut model = floor_girder(girder(false, false, 0., 0.));
    add_rc_columns(&mut model, 600.);
    for index in [0, 1] {
        model.nodes[index].restraint = Dof6Mask::FIXED;
        model.nodes[index + 4].coord[2] = 3000.;
    }
    model.elements[0].end_offsets_mm = [[0., 0., -325.]; 2];
    let adjacency = NodeAdjacency::primary_frame(&model);
    let beam = &model.elements[0];
    assert!(girder_column_faces(&model, beam, &adjacency)
        .unwrap()
        .iter()
        .all(Result::is_err));
    let faces = girder_clear_span_faces(&model, beam, &adjacency)
        .unwrap()
        .map(Result::unwrap);
    assert!(faces.iter().all(|f| f.extended));
    assert_eq!(faces.map(|f| f.face.position_mm), [300., 5700.]);
    let report = analyze_long_combination(&model);
    assert!(
        report.member_checks.iter().any(|(id, _, outcome)| {
            let detail = match outcome {
                CheckOutcome::Checked(result) => &result.detail,
                CheckOutcome::Skipped { reason } => reason,
            };
            *id == ElemId(0)
                && detail.contains("省略可")
                && detail.contains("L=5400.000 mm")
                && detail.contains("両端で柱側面を延長")
        }),
        "{report:?}"
    );

    model.elements[0].end_offsets_mm = [[0., 400., -325.]; 2];
    assert!(
        girder_clear_span_faces(&model, &model.elements[0], &adjacency)
            .unwrap()
            .iter()
            .all(Result::is_err)
    );
    model.elements[0].end_offsets_mm = [[0., 0., -325.]; 2];
    model.nodes[4].coord[0] += 100.;
    assert!(girder_clear_span_faces(&model, &model.elements[0], &adjacency).unwrap()[0].is_err());
}

fn floor_girder_loaded_only_through_secondary_beams(x_stations: [f64; 2]) -> Model {
    let mut model = floor_girder(girder(false, false, 0.0, 0.0));
    let mut add = |id, supports: [SupportMemberId; 2], position| {
        model.unassigned_beams.push(SecondaryMember {
            id: SecondaryMemberId(id),
            ends: SecondaryMemberEnds::Supported(
                supports.map(|support| SecondaryMemberAnchor { support, position }),
            ),
            section: Some(SectionId(1)),
            ..Default::default()
        });
    };
    let cross = [0, 1].map(|id| SupportMemberId::Secondary(SecondaryMemberId(id)));
    add(2, cross, 0.25);
    add(3, cross, 0.75);
    for (beam, position) in model.unassigned_beams[..2].iter_mut().zip(x_stations) {
        let SecondaryMemberEnds::Supported(ref mut ends) = beam.ends else {
            unreachable!()
        };
        ends.iter_mut().for_each(|end| end.position = position);
    }
    model.slabs[0].plate.one_way = Some(OneWayDir::X);
    model.floor_assignment_regions.regions[0].boundary = [
        (SupportMemberId::Secondary(SecondaryMemberId(2)), [0.0, 1.0]),
        (cross[1], [0.25, 0.75]),
        (SupportMemberId::Secondary(SecondaryMemberId(3)), [1.0, 0.0]),
        (cross[0], [0.75, 0.25]),
    ]
    .into_iter()
    .map(|(support, span)| SupportBoundary { support, span })
    .collect();
    model
}

#[test]
fn rc_girder_supporting_floor_through_secondary_beams_uses_the_bare_section() {
    let model = floor_girder_loaded_only_through_secondary_beams([0.25, 0.75]);
    let report = analyze_long_combination(&model);
    let deflection = beam_deflection(&report).unwrap_or_else(|| panic!("{report:?}"));
    // 小梁経由で支持する床板は当該大梁に直接接せず、300×600の矩形総断面を用いる。
    assert_abs_diff_eq!(deflection.ratio, 2.085 / 3.0, epsilon = 1e-10);
}

#[test]
fn secondary_reaction_converted_to_a_tip_node_keeps_its_physical_girder_target() {
    let mut model = floor_girder_loaded_only_through_secondary_beams([0.0, 1.0]);
    model.nodes[0].restraint = Dof6Mask::FIXED;
    model.nodes[1].restraint = Dof6Mask::FREE;
    let beam_map = sepika_load::slab_load::beam_elem_map(&model);
    let loads =
        sepika_load::slab_load::slab_beam_loads_with(&model, |_| 0.02, false, &beam_map).unwrap();
    let (nodal, members) = sepika_load::slab_load::slab_load_case_content(&model, &loads);
    assert!(members.is_empty());
    let p_n = -nodal
        .iter()
        .filter(|load| load.node == NodeId(1))
        .map(|load| load.values[Dof::Uz as usize])
        .sum::<f64>();
    assert!(p_n > 0.0);
    model.load_cases[0].nodal = nodal;
    model.load_cases[0].member = members;
    let report = analyze_long_combination(&model);
    let deflection = beam_deflection(&report).unwrap_or_else(|| panic!("{report:?}"));
    // 矩形総断面の先端集中荷重 PL³/(3EI) + PL/(GA)。
    let delta_mm = p_n * (6000.0_f64.powi(3) / (3.0 * 23000.0 * 5.4e9) + 6000.0 / 1.4375e9);
    assert_abs_diff_eq!(deflection.ratio, delta_mm / 3.0, epsilon = 1e-10);
    assert!(deflection.detail.contains("x=6000.000 mm"));
}

#[test]
fn rc_girder_reports_deflection_unavailable_for_unconfirmed_slab_width_or_material() {
    let baseline = floor_girder(girder(false, false, 0.0, 0.0));
    let mut no_opposite_girder = baseline.clone();
    let cross = [0, 1].map(|id| SupportMemberId::Secondary(SecondaryMemberId(id)));
    no_opposite_girder.unassigned_beams.push(SecondaryMember {
        id: SecondaryMemberId(2),
        ends: SecondaryMemberEnds::Supported(cross.map(|support| SecondaryMemberAnchor {
            support,
            position: 0.75,
        })),
        section: Some(SectionId(1)),
        ..Default::default()
    });
    let edges = &mut no_opposite_girder.floor_assignment_regions.regions[0].boundary;
    edges[1].span = [0.0, 0.75];
    edges[2].support = SupportMemberId::Secondary(SecondaryMemberId(2));
    edges[3].span = [0.75, 0.0];

    let mut different_slab = baseline;
    let mut material = different_slab.materials[0].clone();
    material.id = MaterialId(2);
    material.young = 27_000.0;
    different_slab.materials.push(material);
    different_slab.sections[2].material = Some(MaterialId(2));
    for (model, detail) in [
        (no_opposite_girder, "対向大梁の幅を確認できません"),
        (different_slab, "梁と同じヤング係数の普通コンクリート"),
    ] {
        let report = analyze_long_combination(&model);
        assert!(beam_deflection(&report).is_none());
        assert!(
            report
                .member_checks
                .iter()
                .any(|(id, _, outcome)| *id == ElemId(0)
                    && matches!(outcome, CheckOutcome::Skipped { reason }
                if reason.contains("長期たわみ計算が必要") && reason.contains(detail))),
            "{report:?}"
        );
    }
}

#[test]
fn verified_rc_deflection_rejects_the_same_combination_id_on_a_different_model() {
    use sepika_design_jp::design_load::{DesignLoad, MemberDesignLoad};
    let model = floor_girder(girder(false, false, 0.0, 0.0));
    let solved = linear_static_once(&model, LoadCaseId(0)).unwrap();
    let load = MemberDesignLoad::resolve(
        &model,
        Ok(DesignLoad::Combination(model.combinations[0].id)),
        LoadTerm::Short,
    );
    let check = |input: &Model| {
        sepika_design_jp::run_member_design_checks_from_saved_response(
            input,
            &solved.member_forces,
            &solved.panel_moments,
            &MemberDesignCheckOptions::verified(&load),
        )
    };
    assert_abs_diff_eq!(
        beam_deflection(&check(&model).unwrap()).unwrap().ratio,
        1.416219310653579 / 3.0,
        epsilon = 1e-10
    );
    let mut changed = model.clone();
    changed.combinations[0].terms[1].1 = 0.;
    assert!(check(&changed).is_err_and(|reason| reason.contains("照合したモデル")));
}

#[test]
fn rc_deflection_requires_a_saved_long_combination_and_retains_independent_strength() {
    let model = floor_girder(girder(false, false, 0.0, 0.0));
    let single = analyze(&model, LoadTerm::Long, Some(&TERMS));
    assert!(beam_deflection(&single).is_none());

    let solved = linear_static_once(&model, LoadCaseId(0)).unwrap();
    let report = sepika_design_jp::run_member_design_checks_from_saved_response(
        &model,
        &solved.member_forces,
        &solved.panel_moments,
        &MemberDesignCheckOptions {
            rc_deflection_combination: Some(sepika_core::ids::LoadCombinationId(0)),
            load: MemberLoadSource::Saved(&TERMS),
            ..Default::default()
        },
    )
    .unwrap();
    assert!(beam_deflection(&report).is_none());
    assert!(report.member_checks.iter().any(|(id, _, outcome)| *id == ElemId(0)
        && matches!(outcome, CheckOutcome::Skipped { reason } if reason.contains("荷重ケース・係数が一致しません"))));
    assert!(report.member_checks.iter().any(|(id, _, outcome)| *id == ElemId(0)
        && matches!(outcome, CheckOutcome::Checked(result) if result.components.iter().any(|c| c.kind == CheckKind::Bending))));

    let mut model = model;
    model.slabs.clear();
    model.floor_assignment_regions.regions.clear();
    model.unassigned_beams.clear();
    let result = Analysis::prepare(&model)
        .unwrap()
        .confirmed_linear_combination(&model.combinations[0])
        .unwrap();
    let report = sepika_design_jp::run_confirmed_static_member_design_checks(
        &result,
        &MemberDesignCheckOptions::default(),
    )
    .unwrap();
    assert!(beam_deflection(&report).is_none());
    assert!(report.member_checks.iter().any(|(id, _, outcome)| *id == ElemId(0)
        && matches!(outcome, CheckOutcome::Checked(result) if result.detail.contains("床板を支持しない梁"))));
}

#[test]
fn confirmed_steel_girder_deflection_uses_the_solved_load_even_with_a_different_selection() {
    let model = girder(true, false, 32.0, 32.0);
    let solved = Analysis::prepare(&model)
        .unwrap()
        .confirmed_linear_static(LoadCaseId(0))
        .unwrap();
    for load in [
        MemberLoadSource::Unknown,
        MemberLoadSource::Selected(&[(LoadCaseId(0), 2.0)]),
    ] {
        let report = sepika_design_jp::run_confirmed_static_member_design_checks(
            &solved,
            &MemberDesignCheckOptions {
                load,
                ..Default::default()
            },
        )
        .unwrap();
        let detail = &report.steel_deflection_references[0].1;
        assert!(detail.contains("δ=2.455453 mm, v=+2.455453 mm"), "{detail}");
    }
}

#[test]
fn steel_girder_reports_signed_reference_without_a_deflection_ratio() {
    let model = girder(true, false, 32.0, 32.0);
    let report = analyze(&model, LoadTerm::Long, Some(&TERMS));
    let control = analyze(&model, LoadTerm::Long, None);
    assert_eq!(report.steel_deflection_references.len(), 1);
    let (id, detail) = &report.steel_deflection_references[0];
    assert_eq!(*id, ElemId(0));
    assert!(detail.contains("δ=2.455453 mm, v=+2.455453 mm"), "{detail}");
    assert!(detail.contains("x=3000.000 mm"), "{detail}");
    assert!(control.steel_deflection_references[0]
        .1
        .contains("荷重ケース"));
    for ((_, pos, actual), (_, _, baseline)) in
        report.member_checks.iter().zip(control.member_checks)
    {
        let (CheckOutcome::Checked(actual), CheckOutcome::Checked(baseline)) = (actual, baseline)
        else {
            panic!("鋼の強度検定が未検定になりました");
        };
        assert_eq!(actual.components, baseline.components);
        assert!(actual
            .components
            .iter()
            .all(|component| component.kind != CheckKind::Deflection));
        assert_eq!(actual.detail.contains(detail), *pos == 0.5);
    }
}

#[test]
fn steel_girder_without_a_center_force_explains_unavailable_deflection_on_a_retained_station() {
    let model = girder(true, false, 32.0, 32.0);
    let mut solved = linear_static_once(&model, LoadCaseId(0)).unwrap();
    solved.member_forces[0].1.at.retain(|(pos, _)| *pos != 0.5);
    let report = run_member_design_checks(
        &model,
        &solved.member_forces,
        &solved.panel_moments,
        &MemberDesignCheckOptions {
            load: MemberLoadSource::Saved(&TERMS),
            ..Default::default()
        },
    )
    .unwrap();
    assert_eq!(report.member_checks.len(), 3);
    let detail = &report.steel_deflection_references[0].1;
    assert!(
        detail.contains("中央の解析曲げが不足しています"),
        "{detail}"
    );
    let mut displayed_references = 0;
    for (_, xi, outcome) in &report.member_checks {
        if *xi == 0.5 {
            assert!(
                matches!(outcome, CheckOutcome::Skipped { reason } if reason.contains("解析断面力がありません"))
            );
            continue;
        }
        let CheckOutcome::Checked(result) = outcome else {
            panic!("{outcome:?}");
        };
        assert!(result
            .components
            .iter()
            .all(|c| c.kind != CheckKind::Deflection));
        displayed_references += usize::from(result.detail.contains(detail));
    }
    assert_eq!(displayed_references, 1);
}

#[test]
fn steel_girder_unsupported_conditions_keep_strength_and_explain_missing_deflection() {
    let mut point = girder(true, false, 0.0, 0.0);
    point.load_cases[0].member = vec![fixture::point(3000.0, 45_000.0)];
    let mut cantilever = girder(true, false, 0.0, 0.0);
    cantilever.nodes[0].restraint = Dof6Mask::FIXED;
    cantilever.nodes[1].restraint = Dof6Mask::FREE;
    cantilever.nodes[1].restraint.set_fixed(Dof::Uy);
    cantilever.nodes[1].restraint.set_fixed(Dof::Rx);
    // 横座屈の曲げ図を確認する区間で、自由端のせん断力が丸め誤差と区別できる荷重にする。
    cantilever.load_cases[0].nodal[1].values[Dof::Uz as usize] = -1000.0;
    let mut face = girder(true, false, 0.0, 0.0);
    face.elements[0].rigid_zone.face_i = Some(500.0);
    face.elements[0].rigid_zone.face_j = Some(1000.0);
    for (model, terms, reason) in [
        (point, Some(&TERMS[..]), "集中荷重"),
        (cantilever, Some(&TERMS[..]), "鉛直拘束"),
        (face, Some(&TERMS[..]), "柱フェース"),
        (girder(true, false, 0.0, 0.0), None, "荷重ケース"),
    ] {
        let report = analyze(&model, LoadTerm::Long, terms);
        let strength = report
            .member_checks
            .iter()
            .filter_map(|(_, _, outcome)| match outcome {
                CheckOutcome::Checked(result) => Some(result),
                _ => None,
            })
            .collect::<Vec<_>>();
        assert_eq!(strength.len(), 3, "{reason}: {report:?}");
        assert!(strength.iter().all(|result| result
            .components
            .iter()
            .all(|c| c.kind != CheckKind::Deflection)));
        assert_eq!(report.member_checks.len(), 3);
        assert!(report.steel_deflection_references[0].1.contains(reason));
        assert!(strength[1].detail.contains(reason));
    }
}

#[test]
fn short_term_has_no_deflection_component_or_unavailable_reference() {
    for steel in [false, true] {
        let report = analyze(&girder(steel, false, 0.0, 0.0), LoadTerm::Short, None);
        assert!(report.steel_deflection_references.is_empty());
        assert!(report.member_checks.iter().all(|(_, _, outcome)| {
            matches!(outcome, CheckOutcome::Checked(result)
                if !result.detail.contains("たわみ") && result.components.iter().all(|c| c.kind != CheckKind::Deflection))
        }));
    }
}

#[test]
fn rc_girder_with_wrong_shear_rebar_keeps_a_deflection_failure_without_showing_a_pass() {
    for (applied_moment_knm, expected_ng) in [(0.0, false), (80.0, true)] {
        let mut model = floor_girder(girder(false, false, applied_moment_knm, applied_moment_knm));
        let mut shear_material = model.materials[1].clone();
        shear_material.id = MaterialId(2);
        shear_material.category = MaterialCategory::Steel;
        model.sections[0].shear_rebar_material = Some(shear_material.id);
        model.materials.push(shear_material);

        let report = analyze_long_combination(&model);
        let outcomes: Vec<_> = report
            .member_checks
            .iter()
            .filter(|(id, pos, _)| *id == ElemId(0) && *pos == 0.5)
            .map(|(_, _, outcome)| outcome)
            .collect();
        assert!(outcomes.iter().any(|outcome| matches!(
            outcome,
            CheckOutcome::Skipped { reason } if reason.contains("せん断補強筋材料")
        )));
        let components: Vec<_> = outcomes
            .into_iter()
            .filter_map(|outcome| match outcome {
                CheckOutcome::Checked(result) => Some(result.components.as_slice()),
                CheckOutcome::Skipped { .. } => None,
            })
            .flatten()
            .filter(|component| component.kind == CheckKind::Deflection)
            .collect();
        assert_eq!(components.len(), usize::from(expected_ng), "{components:?}");
        assert!(components.iter().all(|component| component.ratio > 1.0));
    }
}

#[test]
fn rc_girder_uses_both_prepared_faces_and_the_node_span_center() {
    use sepika_solver::statics::analysis::Analysis;

    let mut model = girder(false, true, 0.0, 0.0);
    model.elements[0].rigid_zone.face_i = Some(400.0);
    model.elements[0].rigid_zone.face_j = Some(1000.0);
    let expected = vec![400.0 / 6000.0, 0.5, 1.0 - 1000.0 / 6000.0];
    let solved = Analysis::prepare(&model)
        .unwrap()
        .confirmed_linear_static(LoadCaseId(0))
        .unwrap();
    let report = sepika_design_jp::run_confirmed_static_member_design_checks(
        &solved,
        &MemberDesignCheckOptions {
            term: LoadTerm::Short,
            ..Default::default()
        },
    )
    .unwrap();
    let achieved = report
        .member_checks
        .iter()
        .map(|(_, xi, _)| *xi)
        .collect::<Vec<_>>();
    assert_eq!(achieved, expected);
    assert!(
        report
            .member_checks
            .iter()
            .all(|(_, _, row)| matches!(row, CheckOutcome::Checked(_))),
        "{report:?}"
    );
    assert!(!achieved.contains(&0.45));
}

#[test]
fn rc_girder_checks_the_new_face_but_not_the_center_outside_the_span() {
    use sepika_solver::statics::analysis::Analysis;

    let mut model = girder(false, true, 0.0, 0.0);
    model.elements[0].rigid_zone.face_j = Some(4000.0);
    let solved = Analysis::prepare(&model)
        .unwrap()
        .confirmed_linear_static(LoadCaseId(0))
        .unwrap();
    let responses = solved.member_responses().unwrap();
    let girder = responses.member(ElemId(0)).unwrap();
    let xi = 1.0 / 3.0;
    // 両端固定の一様荷重では両端曲げ45 kN·m、両端反力45 kN。そこから切断面の曲げを求めた。
    assert_abs_diff_eq!(
        girder.recorded_section_forces(xi).unwrap()[5].abs() / 1e6,
        15.0
    );
    assert_abs_diff_eq!(
        girder.recorded_section_forces(0.5).unwrap()[5].abs() / 1e6,
        22.5
    );
    let report = sepika_design_jp::run_confirmed_static_member_design_checks(
        &solved,
        &MemberDesignCheckOptions {
            term: LoadTerm::Short,
            ..Default::default()
        },
    )
    .unwrap();
    let mut checked: Vec<_> = report
        .member_checks
        .iter()
        .filter_map(|(_, pos, outcome)| matches!(outcome, CheckOutcome::Checked(_)).then_some(*pos))
        .collect();
    checked.sort_by(f64::total_cmp);
    assert_eq!(checked, [0.0, xi], "{report:?}");
    assert!(report.member_checks.iter().any(|(_, pos, outcome)| *pos == 0.5
        && matches!(outcome, CheckOutcome::Skipped { reason } if reason.contains("フェース間の外"))), "{report:?}");
}

#[test]
fn verified_rc_girder_does_not_substitute_a_node_end_for_an_unprepared_face() {
    use sepika_solver::statics::analysis::Analysis;
    let mut model = girder(false, true, 0.0, 0.0);
    model.load_cases[0].member = vec![MemberLoad::full_length_uniform(
        ElemId(0),
        [0.0, 0.0, -1.0],
        6000.0,
        200.0,
    )];
    model.elements[0].rigid_zone.face_i = None;
    let solved = Analysis::prepare(&model)
        .unwrap()
        .confirmed_linear_static(LoadCaseId(0))
        .unwrap();
    let report = sepika_design_jp::run_confirmed_static_member_design_checks(
        &solved,
        &MemberDesignCheckOptions {
            term: LoadTerm::Short,
            ..Default::default()
        },
    )
    .unwrap();
    assert!(report
        .member_checks
        .iter()
        .all(|(_, xi, row)| *xi != 0.0 || !matches!(row, CheckOutcome::Checked(_))));
    assert!(report.member_checks.iter().any(|(_, xi, row)| *xi == 0.0
        && matches!(row, CheckOutcome::Skipped { reason } if reason.contains("材端フェース位置を確認できません"))));
    assert!(!report.member_checks.iter().any(|(_, xi, _)| *xi == 0.15));
    assert!(report.member_checks.iter().any(|(_, xi, row)| *xi == 0.5
        && matches!(row, CheckOutcome::Checked(result)
            if result.components.iter().any(|c| c.kind == CheckKind::Bending && c.ratio > 1.0))));
    assert!(report.member_checks.iter().any(|(_, xi, row)| {
        *xi == 0.5
            && matches!(row, CheckOutcome::Skipped { reason }
            if reason.contains("付着検定未算定") && reason.contains("i端のフェース距離"))
    }));
}
