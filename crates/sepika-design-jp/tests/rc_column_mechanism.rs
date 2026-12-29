#[path = "fixtures/rc_column_axial_boundary_model.rs"]
mod column;
#[path = "fixtures/rc_column_mechanism_model.rs"]
mod fixture;
#[path = "fixtures/rc_column_mechanism_reference.rs"]
mod reference;

use fixture::{COLUMN, GIRDER, GIRDER_SECTION, REBAR};
use reference::{CONTINUOUS_SHEAR_RATIO, TERMINAL_SHEAR_RATIO};
use sepika_core::dof::{Dof, Dof6Mask};
use sepika_core::ids::{ElemId, LoadCaseId, NodeId, SectionId, StoryId};
use sepika_core::model::{
    Constraint, ElementKind, EndCondition, FrameSectionUse, GirderTorsionMode, Model, NodalLoad,
    Story,
};
use sepika_core::section_shape::SectionShape;
use sepika_design_jp::rc::{compute_column_mechanism_sum_my, ColumnMechanismTopology};
use sepika_design_jp::{
    run_member_design_checks, CheckKind, CheckOutcome, DesignCheck, DesignCtx, LoadTerm,
    MemberDesignCheckOptions, MemberForcesAt, MemberKind, QdMethod, RcDesign, SeismicQd,
};
use sepika_element::factory::build_behavior;
use sepika_element::frame::beam::{apply_auto_rigid_zones, MemberForces, RigidZoneRule};
use sepika_solver::statics::linear::{
    linear_static_once, superpose_static, RcColumnFaceEnds, RcColumnFaceForce,
};

fn uniform_column_faces(model: &Model, forces: [f64; 6]) -> [(ElemId, RcColumnFaceEnds); 1] {
    let adjacency = sepika_core::adjacency::NodeAdjacency::primary_frame(model);
    let faces = sepika_core::face_distance::rc_column_check_faces(
        model,
        &model.elements[COLUMN.index()],
        &adjacency,
    )
    .unwrap();
    [(
        COLUMN,
        faces.ends.map(|face| {
            face.map(|face| {
                face.map(|face| RcColumnFaceForce {
                    face,
                    forces: Ok(forces.map(Ok)),
                    opposite: None,
                })
            })
        }),
    )]
}

fn section_with_new_shape(
    mut section: sepika_core::model::Section,
    name: &str,
) -> sepika_core::model::Section {
    let rebuilt = section
        .shape
        .take()
        .unwrap()
        .to_section(section.id, name.into());
    sepika_core::model::Section {
        frame_use: section.frame_use,
        material: section.material,
        rebar_material: section.rebar_material,
        shear_rebar_material: section.shear_rebar_material,
        ..rebuilt
    }
}

fn column_with_staggered_beams(diameter: sepika_core::section_shape::RebarSize) -> Model {
    let mut model = fixture::column_with_yielding_head_girders(column::column_model(false, 0.0));
    let Some(SectionShape::RcColumnRect { rebar, .. }) = &mut model.sections[0].shape else {
        unreachable!()
    };
    rebar.main_dia = diameter;
    for node in &mut model.nodes[1..] {
        node.coord[2] = 3600.0;
    }
    model.stories[1].elevation = Some(3600.0);
    for index in 1..=2 {
        let mut node = model.nodes[index + 1].clone();
        node.coord[2] = 0.0;
        node.id = NodeId((index + 3) as u32);
        let mut beam = model.elements[index].clone();
        beam.nodes = [NodeId(0), node.id].into_iter().collect();
        beam.id = ElemId((index + 2) as u32);
        model.nodes.push(node);
        model.elements.push(beam);
    }
    model.elements[2].end_offsets_mm = [[0., 0., -50.]; 2];
    model.elements[4].end_offsets_mm = [[0., 0., 25.]; 2];
    for side in 0..2 {
        let mut end = model.sections[0].clone();
        end.id = SectionId(side + 2);
        let Some(SectionShape::RcColumnRect { rebar, .. }) = &mut end.shape else {
            unreachable!()
        };
        if side == 0 {
            rebar.x = vec![5];
        } else {
            rebar.y = vec![5];
        }
        end.name = format!("端部増筋{side}");
        model.sections.push(end);
    }
    model.set_member_end_sections(COLUMN, [Some(SectionId(2)), Some(SectionId(3))]);
    let mut deep = model.sections[GIRDER_SECTION.index()].clone();
    deep.id = SectionId(4);
    let Some(SectionShape::RcBeamRect { d, .. }) = &mut deep.shape else {
        unreachable!()
    };
    *d = 750.;
    model
        .sections
        .push(section_with_new_shape(deep, "接続大梁750"));
    for id in [ElemId(2), ElemId(4)] {
        model.elements[id.index()].section = Some(SectionId(4));
    }
    model.validate().unwrap();
    model
}

#[test]
fn numeric_column_diameter_requires_an_explicit_length_at_each_cutoff() {
    use sepika_core::adjacency::NodeAdjacency;
    use sepika_core::section_shape::RebarSize;
    use sepika_design_jp::secondary::rc_column_cutoff::{
        rc_column_cutoff_layout, RcColumnCutoffCheck,
    };
    use sepika_design_jp::ultimate::RcBondIntersection;
    let mut model = column_with_staggered_beams(RebarSize::DiameterMm(19.1));
    let adjacency = NodeAdjacency::primary_frame(&model);
    let layout = |model: &Model| {
        rc_column_cutoff_layout(model, &model.elements[0], &adjacency)
            .unwrap()
            .unwrap()
    };
    assert_eq!(layout(&model).standard_length_mm, [None; 2]);
    assert!(layout(&model).positions_mm().iter().all(Result::is_err));
    model.set_rc_column_cutoff_lengths(COLUMN, [None, Some(1630.)]);
    let partial = layout(&model);
    assert!(partial.positions_mm()[0].is_err());
    assert_eq!(partial.positions_mm()[1], Ok(Some(1545.)));
    assert_eq!(partial.bar_count_at_mm(1800.), None);
    let input = RcColumnCutoffCheck {
        check_from_face_mm: 125.,
        check_moment_kn_m: -280.,
        intersection: RcBondIntersection {
            position_mm: 2400.,
            allowable_kn_m: 210.,
            moment_kn_m: -210.,
            reference: "曲げ図".into(),
            same_conditions: true,
        },
    };
    assert_eq!(partial.distances_mm(0, &input), None);
    assert_eq!(partial.distances_mm(1, &input), Some((1505., 250.)));
    model.set_rc_column_cutoff_lengths(COLUMN, [Some(1540.), Some(1630.)]);
    assert_eq!(
        layout(&model).positions_mm(),
        [Ok(Some(1940.)), Ok(Some(1545.))]
    );
}

#[test]
fn column_cutoff_uses_maximum_height_and_distinct_origins_for_staggered_beams() {
    use sepika_core::adjacency::NodeAdjacency;
    use sepika_core::section_shape::{RebarSize, StandardRebar};
    use sepika_design_jp::secondary::rc_column_cutoff::{
        rc_column_cutoff_layout, RcColumnCutoffCheck,
    };
    use sepika_design_jp::ultimate::RcBondIntersection;
    let mut model = column_with_staggered_beams(RebarSize::Standard(StandardRebar::D19));
    let adjacency = NodeAdjacency::primary_frame(&model);
    let layout = rc_column_cutoff_layout(&model, &model.elements[0], &adjacency)
        .unwrap()
        .unwrap();
    // 梁天端 300, 400、梁下端 3175, 3300。D19 の追加筋は 1785 mm。
    assert_eq!(layout.maximum_height_mm, 3000.);
    assert_eq!(layout.origins_mm, [400., 3175.]);
    assert_eq!(layout.through_count, 8);
    assert_eq!(layout.extra_count, [4, 4]);
    assert_eq!(layout.positions_mm(), [Ok(Some(2185.)), Ok(Some(1390.))]);
    assert_eq!(layout.bar_count_at_mm(1389.), Some(12));
    assert_eq!(layout.bar_count_at_mm(1800.), Some(16));
    assert_eq!(layout.bar_count_at_mm(2186.), Some(12));
    model.set_rc_column_cutoff_lengths(COLUMN, [Some(1510.), None]);
    let specified = rc_column_cutoff_layout(&model, &model.elements[0], &adjacency)
        .unwrap()
        .unwrap();
    assert_eq!(specified.positions_mm(), [Ok(Some(1910.)), Ok(Some(1390.))]);
    model.set_rc_column_cutoff_lengths(COLUMN, [None, Some(2776.)]);
    assert!(
        rc_column_cutoff_layout(&model, &model.elements[0], &adjacency)
            .unwrap()
            .unwrap()
            .positions_mm()[1]
            .is_err()
    );
    let mut input = RcColumnCutoffCheck {
        check_from_face_mm: 125.,
        check_moment_kn_m: -280.,
        intersection: RcBondIntersection {
            position_mm: 2400.,
            allowable_kn_m: 210.,
            moment_kn_m: -210.,
            reference: "曲げ図".into(),
            same_conditions: true,
        },
    };
    assert_eq!(layout.distances_mm(1, &input), Some((1660., 250.)));
    input.intersection.moment_kn_m = -215.;
    assert_eq!(layout.distances_mm(1, &input), None);
    let strict =
        sepika_core::face_distance::rc_column_girder_faces(&model, &model.elements[0], &adjacency)
            .unwrap();
    assert!(strict.ends.into_iter().all(|face| face.unwrap().is_err()));
    model.elements[0].nodes.reverse();
    let reversed = rc_column_cutoff_layout(&model, &model.elements[0], &adjacency)
        .unwrap()
        .unwrap();
    assert_eq!(reversed.origins_mm, [425., 3200.]);
    assert_eq!(reversed.maximum_height_mm, 3000.);
}

#[test]
fn column_girder_contact_uses_only_the_connected_column_end_outline() {
    use sepika_core::adjacency::NodeAdjacency;
    let mut model = fixture::column_with_girder(column::column_model(false, 0.0));
    model.elements[1].end_offsets_mm = [[0., 475., 0.]; 2];
    let mut head = model.sections[0].clone();
    head.id = SectionId(2);
    let Some(SectionShape::RcColumnRect { b, d, .. }) = &mut head.shape else {
        unreachable!()
    };
    *b = 800.;
    *d = 800.;
    model
        .sections
        .push(section_with_new_shape(head, "柱頭800角"));
    let adjacency = NodeAdjacency::primary_frame(&model);
    let contact = |model: &Model| {
        let [_, j] = sepika_core::face_distance::rc_column_girder_faces(
            model,
            &model.elements[0],
            &adjacency,
        )
        .unwrap()
        .ends;
        j.unwrap()
    };
    model.set_member_end_sections(COLUMN, [Some(SectionId(2)), None]);
    assert!(contact(&model).is_err());
    model.set_member_end_sections(COLUMN, [None, Some(SectionId(2))]);
    model.validate().unwrap();
    assert_eq!(contact(&model).unwrap().position_mm, 1200.);
}

fn check(
    model: &Model,
    method: QdMethod,
    gravity_n: Option<f64>,
    forces: [f64; 6],
) -> Vec<CheckOutcome> {
    check_stations(model, method, gravity_n, forces, &[0.0, 0.5, 1.0])
}

fn station_report(
    model: &Model,
    method: QdMethod,
    gravity_n: Option<f64>,
    forces: [f64; 6],
    stations: &[f64],
) -> sepika_design_jp::MemberDesignCheckReport {
    station_report_with_amplification(
        model,
        method,
        gravity_n,
        forces,
        stations,
        Default::default(),
    )
}

fn station_report_with_amplification(
    model: &Model,
    method: QdMethod,
    gravity_n: Option<f64>,
    forces: [f64; 6],
    stations: &[f64],
    rc_shear_amplification: [sepika_design_jp::RcShearAmplification; 2],
) -> sepika_design_jp::MemberDesignCheckReport {
    let dist = |force| {
        [(
            COLUMN,
            MemberForces {
                at: stations.iter().map(|&pos| (pos, force)).collect(),
            },
        )]
    };
    let gravity = gravity_n.map(|n| dist([n, 0.0, 0.0, 0.0, 0.0, 0.0]));
    let response_faces = uniform_column_faces(model, forces);
    let gravity_faces =
        gravity_n.map(|n| uniform_column_faces(model, [n, 0.0, 0.0, 0.0, 0.0, 0.0]));
    run_member_design_checks(
        model,
        &dist(forces),
        &[],
        &MemberDesignCheckOptions {
            term: LoadTerm::Short,
            qd_method: method,
            rc_shear_amplification,
            long_member_forces: gravity.as_ref().map(|forces| &forces[..]),
            rc_column_face_forces: &response_faces,
            rc_column_gravity_face_forces: gravity_faces.as_ref().map_or(&[], |faces| &faces[..]),
            ..Default::default()
        },
    )
    .unwrap()
}

fn check_stations(
    model: &Model,
    method: QdMethod,
    gravity_n: Option<f64>,
    forces: [f64; 6],
    stations: &[f64],
) -> Vec<CheckOutcome> {
    station_report(model,method,gravity_n,forces,stations)
    .member_checks
    .into_iter()
    .filter(|(_, _, row)| !matches!(row, CheckOutcome::Skipped {reason} if reason.contains("細長さは別途照査")))
    .filter_map(|(elem, pos, row)| (elem == COLUMN && pos == 0.5).then_some(row))
    .collect()
}

fn yielding_head_model() -> Model {
    fixture::column_with_yielding_head_girders(column::column_model(false, 0.0))
}

fn set_head_story_name(model: &mut Model, name: &str) {
    model.stories[1].name = name.into();
    model.stories[1].node_ids = vec![NodeId(1), NodeId(2), NodeId(3)];
    for node in &mut model.nodes[1..=3] {
        node.story = Some(StoryId(1));
    }
}

fn assert_qd1_shear_ratio(model: &Model, expected: f64) {
    model.validate().unwrap();
    let elem = &model.elements[COLUMN.index()];
    let length = model.member_length(elem);
    let height_mm = elem
        .rigid_zone
        .clear_span_from(length)
        .filter(|mm| *mm > 0.0)
        .unwrap_or(length);
    let outcome = RcDesign.check(
        &MemberForcesAt::from_local(0.5, [-100_000.0, 1000.0, 1000.0, 0.0, 0.0, 0.0]).unwrap(),
        model.element_section(elem).unwrap(),
        model.element_material(elem).unwrap(),
        &DesignCtx {
            term: LoadTerm::Short,
            kind: MemberKind::Column,
            length,
            rc_damage_control: false,
            rebar_material: model.element_rebar_material(elem).cloned(),
            shear_rebar_material: model.element_shear_rebar_material(elem).cloned(),
            seismic_qd: Some(SeismicQd {
                long_at: vec![(
                    0.5,
                    [
                        Some(-100_000.0),
                        Some(0.0),
                        Some(0.0),
                        Some(0.0),
                        Some(0.0),
                        Some(0.0),
                    ],
                )],
                n_factor: 1.5,
                n_mechanism: 1.0,
                q_simple: None,
                clear_length: height_mm,
                method: QdMethod::Qd1,
            }),
            column_sum_my: compute_column_mechanism_sum_my(
                model,
                &ColumnMechanismTopology::new(model),
                elem,
                -100_000.0,
                -100_000.0,
                -100_000.0,
                -100_000.0,
                1.0,
            ),
            ..Default::default()
        },
    );
    let CheckOutcome::Checked(result) = outcome else {
        panic!("{outcome:?}");
    };
    let shear = result
        .components
        .iter()
        .find(|c| c.kind == CheckKind::Shear)
        .unwrap();
    assert!(
        (shear.ratio - expected).abs() < 1e-12,
        "せん断検定比: 結果={}, 期待値={expected}",
        shear.ratio,
    );
}

fn shear_component(rows: &[CheckOutcome]) -> Option<&sepika_design_jp::CheckComponent> {
    rows.iter().find_map(|row| match row {
        CheckOutcome::Checked(result) => result
            .components
            .iter()
            .find(|c| c.kind == CheckKind::Shear),
        CheckOutcome::Skipped { .. } => None,
    })
}

#[test]
fn qd1_distinguishes_an_unconfirmed_face_from_a_confirmed_zero() {
    for circle in [false, true] {
        let mut model = column::column_model(circle, 0.0);
        let check = |model: &Model| {
            check_stations(
                model,
                QdMethod::Qd1,
                Some(-100_000.0),
                [-100_000.0, 100_000.0, 0.0, 0.0, 0.0, 0.0],
                &[0.0, 0.5, 1.0],
            )
        };
        model.elements[COLUMN.index()].rigid_zone.face_i = Some(0.0);
        let unconfirmed = check(&model);
        assert!(shear_component(&unconfirmed).is_none(), "{unconfirmed:?}");
        assert!(
            unconfirmed.iter().any(|row| matches!(
                row, CheckOutcome::Skipped { reason } if reason.contains("内法高さ")
            )),
            "{unconfirmed:?}"
        );

        model.elements[COLUMN.index()].rigid_zone.face_j = Some(0.0);
        let confirmed = check(&model);
        assert!(shear_component(&confirmed).is_some(), "{confirmed:?}");
    }
}

#[test]
fn minimum_identifies_the_independent_qd2_when_only_clear_height_is_unconfirmed() {
    let mut model = column::column_model(false, 0.0);
    model.elements[COLUMN.index()].rigid_zone.face_i = Some(0.0);
    let check = |method| {
        check_stations(
            &model,
            method,
            Some(-100_000.0),
            [-100_000.0, 100_000.0, 0.0, 0.0, 0.0, 0.0],
            &[0.0, 0.5, 1.0],
        )
    };
    let minimum = check(QdMethod::Min);
    let qd2 = check(QdMethod::Qd2);
    let shear = shear_component(&minimum).unwrap_or_else(|| panic!("{minimum:?}"));
    assert_near(
        shear.ratio,
        150_000.0 / reference::COLUMN_ALLOWABLE_SHEAR_N,
        1e-12,
    );
    assert_near(shear.ratio, shear_component(&qd2).unwrap().ratio, 1e-12);
    assert!(
        shear.detail.contains("式(15.9)") && shear.detail.contains("内法高さ"),
        "{shear:?}"
    );

    let ambiguous_gravity = [(
        COLUMN,
        MemberForces {
            at: [0.0, 0.5, 0.5, 1.0]
                .map(|pos| (pos, [-100_000.0, 0.0, 0.0, 0.0, 0.0, 0.0]))
                .to_vec(),
        },
    )];
    let response = [(
        COLUMN,
        MemberForces {
            at: [0.0, 0.5, 1.0]
                .map(|pos| (pos, [-100_000.0, 100_000.0, 0.0, 0.0, 0.0, 0.0]))
                .to_vec(),
        },
    )];
    let rows = run_member_design_checks(
        &model,
        &response,
        &[],
        &MemberDesignCheckOptions {
            term: LoadTerm::Short,
            qd_method: QdMethod::Min,
            long_member_forces: Some(&ambiguous_gravity),
            ..Default::default()
        },
    )
    .unwrap()
    .member_checks
    .into_iter()
    .filter_map(|(id, pos, row)| (id == COLUMN && pos == 0.5).then_some(row))
    .collect::<Vec<_>>();
    assert!(shear_component(&rows).is_none(), "{rows:?}");
}

#[test]
fn qd1_does_not_use_the_external_cut_of_a_point_load_at_the_material_end() {
    use sepika_core::model::{MemberLoad, MemberLoadKind};

    let mut model = column::column_model(false, 0.0);
    model.elements[COLUMN.index()].rigid_zone.face_i = Some(0.0);
    model.elements[COLUMN.index()].rigid_zone.face_j = Some(0.0);
    model.load_cases[0].member.push(MemberLoad::manual(
        COLUMN,
        [0.0, 0.0, -1.0],
        MemberLoadKind::Point {
            a: 0.0,
            p: 50_000.0,
        },
    ));
    let forces = [-100_000.0, 100_000.0, 0.0, 0.0, 0.0, 0.0];
    for method in [QdMethod::Qd1, QdMethod::Min] {
        let rows = check(&model, method, Some(forces[0]), forces);
        assert!(shear_component(&rows).is_none(), "{rows:?}");
        assert!(
            rows.iter()
                .any(|row| matches!(row, CheckOutcome::Skipped { reason }
            if reason.contains("集中荷重の柱区間側の軸力"))),
            "{rows:?}"
        );
    }
}

#[test]
fn qd1_uses_the_same_face_for_the_clear_height_and_both_axial_responses() {
    use sepika_core::face_distance::RcColumnGirderFace;

    let mut model = short_column_with_single_girder();
    model.elements[GIRDER.index()].end_cond[0] = EndCondition::Pinned;
    let n_at_node = -100_000.0;
    let n_at_face = -300_000.0;
    let forces = |q| [n_at_node, q, 0.0, 0.0, 0.0, 0.0];
    let member = |q| {
        [(
            COLUMN,
            MemberForces {
                at: [0.0, 0.5, 1.0].map(|x| (x, forces(q))).to_vec(),
            },
        )]
    };
    let response = member(1_000_000.0);
    let gravity = member(0.0);
    let faces = |n, q| {
        [(
            COLUMN,
            [
                None,
                Some(Ok(RcColumnFaceForce {
                    face: RcColumnGirderFace {
                        position_mm: 900.0,
                        length_mm: 1200.0,
                    },
                    forces: Ok([n, Ok(q), Ok(0.0), Ok(0.0), Ok(0.0), Ok(0.0)]),
                    opposite: None,
                })),
            ],
        )]
    };
    let response_faces = faces(Ok(n_at_face), 1_000_000.0);
    let gravity_faces = faces(Ok(n_at_face), 0.0);
    let check = |method, gravity_faces: &[_], response_faces: &[_]| {
        run_member_design_checks(
            &model,
            &response,
            &[],
            &MemberDesignCheckOptions {
                term: LoadTerm::Short,
                qd_method: method,
                long_member_forces: Some(&gravity),
                rc_column_face_forces: response_faces,
                rc_column_gravity_face_forces: gravity_faces,
                ..Default::default()
            },
        )
        .unwrap()
        .member_checks
        .into_iter()
        .filter_map(|(id, x, row)| (id == COLUMN && x == 0.5).then_some(row))
        .collect::<Vec<_>>()
    };
    for method in [QdMethod::Qd1, QdMethod::Min] {
        let rows = check(method, &gravity_faces, &response_faces);
        let shear = shear_component(&rows).unwrap_or_else(|| panic!("{rows:?}"));
        // 実面900 mm。式(解15.15)の柱脚N=100 kNと柱頭N=300 kNの強軸Myは170.336243、226.169576 kN·m。
        assert_near(
            shear.ratio,
            440_562.021_929_369 / reference::COLUMN_ALLOWABLE_SHEAR_N,
            1e-12,
        );
        assert!(shear.detail.contains("内法高さ 900.000 mm"), "{shear:?}");
        let absent_n = faces(Err("欠落".into()), 0.0);
        for rows in [
            check(method, &absent_n, &response_faces),
            check(method, &gravity_faces, &[]),
        ] {
            assert!(shear_component(&rows).is_none(), "{rows:?}");
            assert!(rows.iter().any(|row| matches!(row, CheckOutcome::Skipped { reason }
                if reason.contains("柱端の") && reason.contains("軸力") && !reason.contains("QD2へ切替"))), "{rows:?}");
        }
    }
    assert!(shear_component(&check(QdMethod::Qd2, &[], &[])).is_some());
}

#[test]
fn no_qd2_switch_when_the_confirmed_girder_faces_touch_or_overlap() {
    let mut model = fixture::column_with_reversible_girders(column::column_model(false, 0.0), 2, 3);
    for height_mm in [600.0, 500.0] {
        for node in &mut model.nodes[1..] {
            if (0.0..=1500.0).contains(&node.coord[2]) && node.coord[2] > 0.0 {
                node.coord[2] = height_mm;
            }
        }
        let force = [-100_000.0, 100_000.0, 0.0, 0.0, 0.0, 0.0];
        let response = [(
            COLUMN,
            MemberForces {
                at: [0.0, 0.5, 1.0].map(|x| (x, force)).to_vec(),
            },
        )];
        for method in [QdMethod::Qd1, QdMethod::Min] {
            let rows = run_member_design_checks(
                &model,
                &response,
                &[],
                &MemberDesignCheckOptions {
                    term: LoadTerm::Short,
                    qd_method: method,
                    long_member_forces: Some(&response),
                    ..Default::default()
                },
            )
            .unwrap()
            .member_checks
            .into_iter()
            .filter_map(|(id, _, row)| (id == COLUMN).then_some(row))
            .collect::<Vec<_>>();
            assert!(shear_component(&rows).is_none(), "{height_mm}: {rows:?}");
            assert!(
                rows.iter()
                    .any(|row| matches!(row, CheckOutcome::Skipped { reason }
                if reason.contains("正の長さの柱区間がありません"))),
                "{height_mm}: {rows:?}"
            );
        }
    }
}

#[test]
fn wing_column_requires_wall_bars_and_uses_opening_height_only_when_connected() {
    use sepika_core::ids::WallPlateId;
    use sepika_core::model::{WallOpening, WallPlate, WallSlit};

    let mut model = fixture::column_with_reversible_girders(column::column_model(false, 0.0), 2, 3);
    let mut side_column = model.elements[COLUMN.index()].clone();
    side_column.id = ElemId(model.elements.len() as u32);
    side_column.nodes = [NodeId(7), NodeId(2)].into_iter().collect();
    model.elements.push(side_column);
    let wall_section_id = SectionId(model.sections.len() as u32);
    let mut section = SectionShape::RcWall {
        thickness: 150.0,
        bars: {
            use sepika_core::section_shape::{StandardRebar, WallBar, WallBars};
            WallBars::both(WallBar::single(StandardRebar::D10, 0.0))
        },
    }
    .to_section(wall_section_id, "開口付きRC壁版".into());
    section.frame_use = Some(FrameSectionUse::Wall);
    section.material = model.sections[0].material;
    section.rebar_material = Some(REBAR);
    model.sections.push(section);
    let plate = model.add_enclosed_wall_plate_from_nodes(
        &[NodeId(0), NodeId(7), NodeId(2), NodeId(1)],
        WallPlate {
            opening_height_uses_beam_tops: false,
            id: WallPlateId(0),
            section: Some(wall_section_id),
            dl_support: None,
            self_weight_shares: Vec::new(),
            opening_weight: 0.0,
            openings: vec![WallOpening {
                reinforcement: None,
                width: 2000.0,
                height: 500.0,
                offset: Some([1000.0, 500.0]),
            }],
            loads: Vec::new(),
            slit: WallSlit::default(),
        },
    );
    let sides = model
        .wall_plate(plate)
        .unwrap()
        .column_face_nodes(&model)
        .unwrap();
    let target = sides.iter().position(|&n| n == NodeId(0)).unwrap();
    let force = [-100_000.0, 100_000.0, 0.0, 0.0, 0.0, 0.0];
    for cut in [None, Some(1 - target), Some(target)] {
        model.wall_plates[plate.index()].slit.column_face = [0, 1].map(|side| Some(side) == cut);
        for method in [QdMethod::Qd1, QdMethod::Min] {
            let rows = check(&model, method, Some(force[0]), force);
            if cut == Some(target) {
                assert!(shear_component(&rows).is_some(), "{rows:?}");
            } else {
                assert!(shear_component(&rows).is_none(), "{rows:?}");
                assert!(
                    rows.iter()
                        .any(|row| matches!(row, CheckOutcome::Skipped {reason}
                    if reason.contains("壁の材軸方向の鉄筋比が未指定"))),
                    "{rows:?}"
                );
            }
        }
    }
    let slit = &mut model.wall_plates[plate.index()].slit;
    slit.column_face = [false; 2];
    slit.beam_face = [true; 2];
    let detached = check(&model, QdMethod::Qd1, Some(force[0]), force);
    assert!(shear_component(&detached).is_some(), "{detached:?}");

    model.wall_plates[plate.index()].slit.beam_face = [false; 2];
    let wall = &mut model.sections[wall_section_id.index()];
    let Some(SectionShape::RcWall { thickness, bars }) = &mut wall.shape else {
        unreachable!()
    };
    bars.vertical.pitch_mm = bars.vertical.dia.area_mm2() / (*thickness * (0.0025));
    bars.horizontal.pitch_mm = bars.horizontal.dia.area_mm2() / (*thickness * (0.0025));
    wall.shear_rebar_material = Some(REBAR);
    for cut in [None, Some(1 - target), Some(target)] {
        model.wall_plates[plate.index()].slit.column_face = [0, 1].map(|side| Some(side) == cut);
        let rows = check(&model, QdMethod::Qd1, Some(force[0]), force);
        let shear = shear_component(&rows).unwrap_or_else(|| panic!("{rows:?}"));
        assert_eq!(
            shear.detail.contains("QD1用内法 500.0 mm"),
            cut != Some(target),
            "{shear:?}"
        );
    }
}

#[test]
fn qd1_terminal_column_uses_full_head_girder_moment() {
    let mut model = yielding_head_model();
    assert_qd1_shear_ratio(&model, TERMINAL_SHEAR_RATIO);

    model.elements[COLUMN.index()].nodes.swap(0, 1);
    fixture::add_column_above(&mut model, NodeId(2), ElementKind::Beam);
    set_head_story_name(&mut model, "B1F");
    let mut higher_story = Story::new(StoryId(2), "RF".into(), Some(4500.0), Some(0.0));
    let higher_node = model.nodes.last_mut().unwrap();
    higher_node.story = Some(higher_story.id);
    higher_story.node_ids.push(higher_node.id);
    model.stories.push(higher_story);
    model.constraints.push(Constraint::rigid_diaphragm(
        StoryId(1),
        NodeId(1),
        vec![NodeId(2), NodeId(3)],
    ));
    assert_qd1_shear_ratio(&model, TERMINAL_SHEAR_RATIO);
}

#[test]
fn qd1_continuous_column_uses_half_head_girder_moment() {
    let kind = ElementKind::Beam;
    let mut model = yielding_head_model();
    model.elements[COLUMN.index()].nodes.swap(0, 1);
    fixture::add_column_above(&mut model, NodeId(1), kind);
    set_head_story_name(&mut model, "RF");
    let upper = model.elements.last_mut().unwrap();
    upper.nodes.swap(0, 1);
    upper.end_offsets_mm[1] = [100.0, -70.0, 40.0];
    if kind == ElementKind::Beam {
        let steel = &mut model.materials[fixture::WRONG_REBAR.index()];
        steel.name = "SN400B".into();
        steel.fy = Some(235.0);
        let steel_section = SectionId(2);
        let mut section = SectionShape::SteelH {
            height: 400.0,
            width: 200.0,
            web_thick: 8.0,
            flange_thick: 13.0,
            root_r: Some(0.0),
        }
        .to_section(steel_section, "上階の鉄骨柱".into());
        section.frame_use = Some(FrameSectionUse::Column);
        section.material = Some(steel.id);
        model.sections.push(section);
        upper.section = Some(steel_section);
    }
    assert_qd1_shear_ratio(&model, CONTINUOUS_SHEAR_RATIO);
}

#[test]
fn qd1_continuous_column_compares_the_reduced_girder_moments() {
    for (head_bars, foot_bars, expected_n) in [
        (2, 1, reference::REVERSIBLE_ONE_BAR_FOOT_QD1_N),
        (2, 3, reference::TWO_HEAD_GIRDERS_HALF_QD1_N),
        (4, 3, reference::REVERSIBLE_THREE_BAR_FOOT_QD1_N),
    ] {
        let mut model = fixture::column_with_reversible_girders(
            column::column_model(false, 0.0),
            head_bars,
            foot_bars,
        );
        let ratio = expected_n / reference::COLUMN_ALLOWABLE_SHEAR_N;
        assert_qd1_shear_ratio(&model, ratio);
        for elem in &mut model.elements {
            elem.nodes.swap(0, 1);
        }
        assert_qd1_shear_ratio(&model, ratio);
    }
}

#[test]
fn qd1_chooses_the_foot_when_both_unscaled_girder_sums_are_below_column_yield() {
    let mut model = fixture::column_with_reversible_girders(column::column_model(false, 0.0), 2, 1);
    let Some(SectionShape::RcColumnRect { rebar, .. }) = &mut model.sections[0].shape else {
        unreachable!();
    };
    rebar.x = vec![4];
    rebar.y = vec![4];
    // 柱My=217.288602 kN·m、未係数の梁和は柱頭190.333125 kN·m・柱脚95.166562 kN·m。
    assert_qd1_shear_ratio(
        &model,
        176_581.255_475_634 / reference::COLUMN_ALLOWABLE_SHEAR_N,
    );
}

#[test]
fn qd1_excludes_slab_supported_girder_yield_without_changing_qd2() {
    let forces = [-100_000.0, 1000.0, 1000.0, 0.0, 0.0, 0.0];
    for (continuous, height_mm, bare_n, slab_n) in [
        (
            false,
            1700.0,
            156_178.120_903_194,
            reference::TERMINAL_SLAB_HEAD_QD1_N,
        ),
        (
            true,
            1500.0,
            208_303.442_920_260,
            reference::CONTINUOUS_SLAB_HEAD_QD1_N,
        ),
    ] {
        let (mut model, edge) =
            fixture::column_with_slab_sensitive_head(column::column_model(false, 0.0), continuous);
        let column_mechanism = |model: &Model| {
            compute_column_mechanism_sum_my(
                model,
                &ColumnMechanismTopology::new(model),
                &model.elements[COLUMN.index()],
                -100_000.0,
                -100_000.0,
                -100_000.0,
                -100_000.0,
                1.0,
            )
            .unwrap()
        };
        let qd2 = |model: &Model| {
            check_stations(
                model,
                QdMethod::Qd2,
                Some(-100_000.0),
                forces,
                &[0.0, 0.5, 1.0],
            )
        };
        let bare_qd2 = qd2(&model);
        let bare_mechanism = column_mechanism(&model);
        assert_near(
            *bare_mechanism.qy.as_ref().unwrap().as_ref().unwrap() / height_mm,
            bare_n,
            1e-6,
        );
        assert_qd1_shear_ratio(&model, bare_n / reference::COLUMN_ALLOWABLE_SHEAR_N);
        fixture::attach_slab(&mut model, edge);
        assert_qd1_shear_ratio(&model, slab_n / reference::COLUMN_ALLOWABLE_SHEAR_N);
        let slab_mechanism = column_mechanism(&model);
        assert_near(
            slab_mechanism.qy.unwrap().unwrap() / height_mm,
            slab_n,
            1e-6,
        );
        assert_eq!(slab_mechanism.qz.unwrap(), bare_mechanism.qz.unwrap());

        for method in [QdMethod::Qd1, QdMethod::Min] {
            let rows = check_stations(&model, method, Some(-100_000.0), forces, &[0.0, 0.5, 1.0]);
            let [CheckOutcome::Checked(result)] = &rows[..] else {
                panic!("{rows:?}");
            };
            let detail = &result
                .components
                .iter()
                .find(|c| c.kind == CheckKind::Shear)
                .unwrap()
                .detail;
            let adopted_n = if method == QdMethod::Qd1 {
                slab_n * height_mm / if continuous { 900.0 } else { 1400.0 }
            } else {
                1500.0
            };
            assert!(
                detail.contains("Qy方向の柱頭") && detail.contains("梁端降伏曲げを確認できない"),
                "{detail}"
            );
            assert!(
                detail.contains(&format!("採用した設計用せん断力 {adopted_n:.1} N")),
                "{detail}"
            );
            assert!(!detail.contains("Qz方向"), "{detail}");
        }
        assert_eq!(bare_qd2, qd2(&model));
        let absent_end = check_stations(&model, QdMethod::Qd1, Some(-100_000.0), forces, &[0.5]);
        if continuous {
            assert!(shear_component(&absent_end).is_some(), "{absent_end:?}");
        } else {
            assert!(
                absent_end.iter().any(|outcome| matches!(
                    outcome, CheckOutcome::Skipped { reason }
                        if reason.contains("柱端の重力参照軸力が不足")
                )),
                "{absent_end:?}"
            );
        }
        let mut bending_ng = forces;
        bending_ng[5] = 300e6;
        let rows = check(&model, QdMethod::Qd1, Some(-100_000.0), bending_ng);
        assert!(rows.iter().any(|outcome| matches!(
            outcome, CheckOutcome::Checked(result)
                if result.components.iter().any(|c| c.kind == CheckKind::AxialBending && c.ratio > 1.0)
        )), "{rows:?}");
    }
}

#[test]
fn qd1_keeps_an_independent_girder_candidate_when_the_other_end_supports_a_slab() {
    for (head_bars, foot_bars, slab_edge, expected_n) in [
        (
            2,
            1,
            [NodeId(1), NodeId(2)],
            reference::REVERSIBLE_ONE_BAR_FOOT_QD1_N,
        ),
        (4, 1, [NodeId(0), NodeId(8)], 227_114.990_935_399),
        (
            2,
            1,
            [NodeId(0), NodeId(7)],
            reference::TWO_HEAD_GIRDERS_HALF_QD1_N,
        ),
    ] {
        let mut model = fixture::column_with_reversible_girders(
            column::column_model(false, 0.0),
            head_bars,
            foot_bars,
        );
        let strong_qd1_n = |model: &Model| {
            compute_column_mechanism_sum_my(
                model,
                &ColumnMechanismTopology::new(model),
                &model.elements[COLUMN.index()],
                -100_000.0,
                -100_000.0,
                -100_000.0,
                -100_000.0,
                1.0,
            )
            .unwrap()
            .qy
            .unwrap()
            .unwrap()
                / 1500.0
        };
        assert_near(
            strong_qd1_n(&model),
            reference::REVERSIBLE_ONE_BAR_FOOT_QD1_N,
            1e-6,
        );
        fixture::attach_slab(&mut model, slab_edge);
        assert_qd1_shear_ratio(&model, expected_n / reference::COLUMN_ALLOWABLE_SHEAR_N);
        assert_near(strong_qd1_n(&model), expected_n, 1e-6);
    }
}

#[test]
fn qd1_new_head_yield_requires_the_girders_to_bend_about_the_column_axis() {
    for (far_y, far_z, reference, expected_n) in [
        (
            0.0,
            1500.0,
            [0.0, 0.0, 1.0],
            reference::TWO_HEAD_GIRDERS_HALF_QD1_N,
        ),
        (
            0.0,
            1600.0,
            [0.0, 0.0, 1.0],
            reference::TWO_HEAD_GIRDERS_HALF_QD1_N,
        ),
        (750.0, 1500.0, [0.0, 0.0, 1.0], 227_114.990_935_399),
        (0.0, 1500.0, [0.0, 1.0, 0.0], 227_114.990_935_399),
        (0.0, 1500.0, [1.0, 0.0, 1e-13], 227_114.990_935_399),
    ] {
        let mut model =
            fixture::column_with_reversible_girders(column::column_model(false, 0.0), 2, 4);
        model.nodes[2].coord = [4000.0, far_y, far_z];
        model.elements[1].local_axis.ref_vector = reference;
        assert_strong_qd1_demand(&model, expected_n);
    }
}

#[test]
fn qd1_issue1970_requires_matching_real_bending_axes_for_both_head_candidates() {
    use sepika_element::transform::LocalFrame;

    for (far_y, far_z, ref_vector, far_offset, y_components, four_bar_n, three_bar_n) in [
        (
            0.0,
            1500.0,
            [0.0, 0.0, 1.0],
            [0.0; 3],
            [0.0, 0.0, 1.0],
            208_303.442_920_260,
            177_001.870_356_953,
        ),
        (
            0.0,
            1500.0,
            [0.0, 1.0, 0.0],
            [0.0; 3],
            [0.0, 1.0, 0.0],
            reference::FOUR_BAR_COLUMN_ENDS_QD1_N,
            reference::THREE_BAR_COLUMN_ENDS_QD1_N,
        ),
        (
            0.0,
            1500.0,
            [1.0, 0.0, 1e-13],
            [0.0; 3],
            [0.0, 1.0, 0.0],
            reference::FOUR_BAR_COLUMN_ENDS_QD1_N,
            reference::THREE_BAR_COLUMN_ENDS_QD1_N,
        ),
        (
            3000.0,
            1500.0,
            [0.0, 0.0, 1.0],
            [0.0; 3],
            [0.6, 0.0, 0.8],
            reference::FOUR_BAR_COLUMN_ENDS_QD1_N,
            reference::THREE_BAR_COLUMN_ENDS_QD1_N,
        ),
        (
            0.0,
            4500.0,
            [0.0, 0.0, 1.0],
            [0.0; 3],
            [0.0, 0.0, 1.0],
            208_303.442_920_260,
            177_001.870_356_953,
        ),
        (
            0.0,
            1500.0,
            [0.0, 0.0, 1.0],
            [0.0, 3000.0, 0.0],
            [0.6, 0.0, 0.8],
            reference::FOUR_BAR_COLUMN_ENDS_QD1_N,
            reference::THREE_BAR_COLUMN_ENDS_QD1_N,
        ),
    ] {
        for (column_bars, expected_n) in [(4, four_bar_n), (3, three_bar_n)] {
            let mut model =
                fixture::column_for_head_axis_comparison(column::column_model(false, 0.0));
            model.nodes[2].coord = [4000.0, far_y, far_z];
            let girder = &mut model.elements[fixture::GIRDER.index()];
            girder.local_axis.ref_vector = ref_vector;
            girder.end_offsets_mm[1] = far_offset;
            let [i, j] = model
                .primary_frame_axis_end_positions(&model.elements[fixture::GIRDER.index()])
                .unwrap()
                .unwrap();
            let frame = LocalFrame::from_nodes(i, j, ref_vector).unwrap();
            for (axis, expected) in frame.rot.into_iter().zip(y_components) {
                assert_near(axis[1].abs(), expected, 1e-12);
            }
            let Some(SectionShape::RcColumnRect { rebar, .. }) = &mut model.sections[0].shape
            else {
                unreachable!();
            };
            rebar.x = vec![column_bars];
            rebar.y = vec![column_bars];
            let strong_ratio = expected_n / reference::COLUMN_ALLOWABLE_SHEAR_N;
            let weak_column_ends_n = match column_bars {
                3 => 151_409.993_956_933,
                4 => 193_145.424_041_342,
                _ => unreachable!(),
            };
            // 幅600 mm、有効せい340.5 mmの短期許容せん断力 [N]。
            let expected_ratio = if far_z != 1500.0 {
                strong_ratio.max(weak_column_ends_n / 214_801.725_030_993)
            } else {
                strong_ratio
            };
            assert_qd1_shear_ratio(&model, expected_ratio);
            assert_strong_qd1_demand(&model, expected_n);
        }
    }
}

fn assert_strong_qd1_demand(model: &Model, expected_n: f64) {
    let mechanism = compute_column_mechanism_sum_my(
        model,
        &ColumnMechanismTopology::new(model),
        &model.elements[COLUMN.index()],
        -100_000.0,
        -100_000.0,
        -100_000.0,
        -100_000.0,
        1.0,
    )
    .unwrap();
    assert_near(mechanism.qy.unwrap().unwrap() / 1500.0, expected_n, 1e-6);
}

#[test]
fn qd1_terminal_column_excludes_rotated_head_girders_and_never_replaces_the_foot() {
    let mut terminal_head = yielding_head_model();
    let mut terminal_foot =
        fixture::column_with_legacy_foot_girders(column::column_model(false, 0.0));
    for (axis_reference, head_n, foot_n) in [
        (
            [0.0, 0.0, 1.0],
            reference::TWO_HEAD_GIRDERS_HALF_QD1_N,
            reference::THREE_BAR_COLUMN_ENDS_QD1_N,
        ),
        (
            [0.0, 1.0, 0.0],
            reference::THREE_BAR_COLUMN_ENDS_QD1_N,
            reference::THREE_BAR_COLUMN_ENDS_QD1_N,
        ),
    ] {
        terminal_head.elements[fixture::GIRDER.index()]
            .local_axis
            .ref_vector = axis_reference;
        terminal_foot.elements[6].local_axis.ref_vector = axis_reference;
        for (model, expected_n) in [(&terminal_head, head_n), (&terminal_foot, foot_n)] {
            assert_qd1_shear_ratio(model, expected_n / reference::COLUMN_ALLOWABLE_SHEAR_N);
            assert_strong_qd1_demand(model, expected_n);
        }
    }
}

#[test]
fn qd1_issue1970_excludes_an_unassigned_skew_girder_in_both_directions() {
    let mut model = fixture::column_with_reversible_girders(column::column_model(false, 0.0), 2, 4);
    assert_qd1_shear_ratio(
        &model,
        reference::TWO_HEAD_GIRDERS_HALF_QD1_N / reference::COLUMN_ALLOWABLE_SHEAR_N,
    );
    for off_axis_x_mm in [3000.0, 1e-14] {
        model.nodes[3].coord[0] = off_axis_x_mm;
        assert_qd1_shear_ratio(
            &model,
            reference::THREE_BAR_COLUMN_ENDS_QD1_N / reference::COLUMN_ALLOWABLE_SHEAR_N,
        );
        let [strong, weak] = column_qd1_by_direction(&model, [-100_000.0; 2], 1500.0);
        assert_near(strong, reference::THREE_BAR_COLUMN_ENDS_QD1_N, 1e-6);
        assert_near(weak, 151_409.993_956_933, 1e-6);
    }
}

#[test]
fn qd1_issue1970_keeps_an_independent_candidate_at_the_other_end() {
    let mut general =
        fixture::column_with_reversible_girders(column::column_model(false, 0.0), 2, 1);
    general.elements[fixture::GIRDER.index()]
        .local_axis
        .ref_vector = [0.0, 1.0, 0.0];
    assert_qd1_shear_ratio(
        &general,
        reference::REVERSIBLE_ONE_BAR_FOOT_QD1_N / reference::COLUMN_ALLOWABLE_SHEAR_N,
    );

    let mut general =
        fixture::column_with_reversible_girders(column::column_model(false, 0.0), 2, 4);
    let Some(SectionShape::RcColumnRect { rebar, .. }) = &mut general.sections[0].shape else {
        unreachable!()
    };
    rebar.x = vec![4];
    rebar.y = vec![4];
    general.elements[fixture::GIRDER.index()]
        .local_axis
        .ref_vector = [0.0, 1.0, 0.0];
    assert_qd1_shear_ratio(
        &general,
        reference::CONTINUOUS_SLAB_HEAD_QD1_N / reference::COLUMN_ALLOWABLE_SHEAR_N,
    );

    let mut terminal = fixture::column_with_legacy_foot_girders(column::column_model(false, 0.0));
    terminal.elements[6].local_axis.ref_vector = [0.0, 1.0, 0.0];
    let section = &mut terminal.sections[GIRDER_SECTION.index()];
    let Some(SectionShape::RcBeamRect { rebar, .. }) = &mut section.shape else {
        unreachable!()
    };
    rebar.top = vec![1];
    rebar.bottom = vec![1];
    assert_qd1_shear_ratio(&terminal, TERMINAL_SHEAR_RATIO);

    terminal.elements[fixture::GIRDER.index()]
        .local_axis
        .ref_vector = [0.0, 1.0, 0.0];
    terminal.elements[6].local_axis.ref_vector = [0.0, 0.0, 1.0];
    assert_qd1_shear_ratio(
        &terminal,
        reference::THREE_BAR_COLUMN_ENDS_QD1_N / reference::COLUMN_ALLOWABLE_SHEAR_N,
    );
}

#[test]
fn qd1_issue1970_far_end_eccentricity_does_not_confirm_the_same_mechanism_as_section_rotation() {
    let mut model = fixture::column_with_reversible_girders(column::column_model(false, 0.0), 2, 4);
    let Some(SectionShape::RcColumnRect { rebar, .. }) = &mut model.sections[0].shape else {
        unreachable!()
    };
    rebar.x = vec![4];
    rebar.y = vec![4];
    for (reference_axis, far_offset, expected_n) in [
        (
            [0.0, 1.0, 0.0],
            [0.0; 3],
            reference::CONTINUOUS_SLAB_HEAD_QD1_N,
        ),
        (
            [0.0, 0.0, 1.0],
            [0.0, 3000.0, 0.0],
            reference::FOUR_BAR_COLUMN_ENDS_QD1_N,
        ),
    ] {
        let girder = &mut model.elements[fixture::GIRDER.index()];
        girder.local_axis.ref_vector = reference_axis;
        girder.end_offsets_mm[1] = far_offset;
        assert_qd1_shear_ratio(&model, expected_n / reference::COLUMN_ALLOWABLE_SHEAR_N);
        assert_strong_qd1_demand(&model, expected_n);
    }
}

#[test]
fn qd1_issue1970_applies_end_conditions_to_a_skew_girder_outside_the_plan_assignment() {
    let mut model = fixture::column_with_reversible_girders(column::column_model(false, 0.0), 2, 4);
    let Some(SectionShape::RcColumnRect { rebar, .. }) = &mut model.sections[0].shape else {
        unreachable!()
    };
    rebar.x = vec![4];
    rebar.y = vec![4];
    model.stress_cfg.consider_rigid_zones = false;

    for (node_y_mm, far_offset_y_mm, connection, expected_n) in [
        (
            4000.0,
            0.0,
            EndCondition::Fixed,
            reference::CONTINUOUS_SLAB_HEAD_QD1_N,
        ),
        (
            4000.0,
            0.0,
            EndCondition::SemiRigid { k_theta: 1e8 },
            reference::FOUR_BAR_COLUMN_ENDS_QD1_N,
        ),
        (
            5000.0,
            -1000.0,
            EndCondition::Fixed,
            reference::FOUR_BAR_COLUMN_ENDS_QD1_N,
        ),
    ] {
        model.nodes[2].coord = [3000.0, node_y_mm, 1500.0];
        let girder = &mut model.elements[fixture::GIRDER.index()];
        girder.end_cond[0] = connection;
        girder.end_offsets_mm[1][1] = far_offset_y_mm;
        assert_qd1_shear_ratio(&model, expected_n / reference::COLUMN_ALLOWABLE_SHEAR_N);
        assert_strong_qd1_demand(&model, expected_n);
    }
}

#[test]
fn missing_gravity_holds_qd_and_preserves_independent_bending_failure() {
    let model = fixture::column_with_reversible_girders(column::column_model(false, 0.0), 2, 4);
    let force = [-100_000.0, 1_000_000.0, 400_000.0, 0.0, 0.0, 300e6];
    let response = [(
        COLUMN,
        MemberForces {
            at: [0.0, 0.5, 1.0].map(|xi| (xi, force)).to_vec(),
        },
    )];
    let other_gravity = [(fixture::GIRDER, response[0].1.clone())];
    let response_faces = uniform_column_faces(&model, force);
    for method in [QdMethod::Qd1, QdMethod::Min] {
        for (gravity, gravity_error) in [
            (Some(&[][..]), None),
            (Some(&other_gravity[..]), None),
            (None, Some("採用荷重ケースの重力参照がありません")),
        ] {
            let rows = run_member_design_checks(
                &model,
                &response,
                &[],
                &MemberDesignCheckOptions {
                    term: LoadTerm::Short,
                    qd_method: method,
                    long_member_forces: gravity,
                    rc_column_gravity_error: gravity_error,
                    rc_column_face_forces: &response_faces,
                    ..Default::default()
                },
            )
            .unwrap()
            .member_checks
            .into_iter()
            .filter_map(|(id, pos, row)| (id == COLUMN && pos == 0.5).then_some(row))
            .collect::<Vec<_>>();
            assert!(shear_component(&rows).is_none(), "{rows:?}");
            assert!(
                rows.iter().any(|row| matches!(row,
                    CheckOutcome::Skipped { reason } if reason.contains("柱端の重力参照軸力が不足")
                )),
                "{rows:?}"
            );
            assert!(
                rows.iter().any(|row| matches!(row,
                    CheckOutcome::Checked(result) if result.components.iter().any(
                        |c| c.kind == CheckKind::AxialBending && c.ratio > 1.0
                    )
                )),
                "{rows:?}"
            );
        }
    }
}

#[test]
fn stepped_girder_faces_use_the_shorter_clear_height_for_qd1() {
    let mut model = yielding_head_model();
    model.elements[fixture::GIRDER.index()]
        .local_axis
        .ref_vector = [0.0, 1.0, 0.0];
    let force = [-100_000.0, 100_000.0, 0.0, 0.0, 0.0, 300e6];
    let qd1 = check(&model, QdMethod::Qd1, Some(-100_000.0), force);
    assert!(shear_component(&qd1).unwrap().detail.contains("内法高さ"));
    for rows in [&qd1, &check(&model, QdMethod::Min, Some(-100_000.0), force)] {
        assert!(
            rows.iter().any(|row| matches!(row,
                CheckOutcome::Checked(result) if result.components.iter().any(
                    |c| c.kind == CheckKind::AxialBending && c.ratio > 1.0
                )
            )),
            "{rows:?}"
        );
    }
    let min = check(&model, QdMethod::Min, Some(-100_000.0), force);
    let shear = shear_component(&min).unwrap();
    assert!(matches!(
        shear.section.as_ref().unwrap().comparison,
        sepika_design_jp::SectionComparison::RcShear {
            method: [Some(QdMethod::Qd2), _],
            ..
        }
    ));
    assert_near(
        shear.ratio,
        150_000.0 / reference::COLUMN_ALLOWABLE_SHEAR_N,
        1e-12,
    );
}

#[test]
fn 上下に大梁のある柱で実材端だけが小径の下限を外れた場合も未算定を残す() {
    let mut model = yielding_head_model();
    for node in &mut model.nodes[1..] {
        node.coord[2] = 8600.;
    }
    for index in 1..=2 {
        let mut node = model.nodes[index + 1].clone();
        node.coord[2] = 0.;
        node.id = NodeId(model.nodes.len() as u32);
        let mut beam = model.elements[index].clone();
        beam.nodes = [NodeId(0), node.id].into_iter().collect();
        beam.id = ElemId(model.elements.len() as u32);
        model.nodes.push(node);
        model.elements.push(beam);
    }
    for node in &mut model.nodes[2..] {
        node.restraint = Dof6Mask::PINNED;
    }
    for (id, width_mm) in [(0, 600.), (model.sections.len(), 300.)] {
        let mut shape = model.sections[0].shape.clone().unwrap();
        let SectionShape::RcColumnRect { b, .. } = &mut shape else {
            unreachable!()
        };
        *b = width_mm;
        let mut section = shape.to_section(SectionId(id as u32), format!("C{id}"));
        let original = &model.sections[0];
        section.frame_use = original.frame_use;
        section.material = original.material;
        section.rebar_material = original.rebar_material;
        section.shear_rebar_material = original.shear_rebar_material;
        if id == 0 {
            model.sections[0] = section;
        } else {
            model.sections.push(section);
        }
    }
    let narrow = model.sections.last().unwrap().id;
    for side in [0, 1] {
        let mut ends = [None, None];
        ends[side] = Some(narrow);
        model.set_member_end_sections(COLUMN, ends);
        let force = [-100000., 1000., 0., 0., 0., 0.];
        let face_forces = uniform_column_faces(&model, force);
        let face = face_forces[0].1[side]
            .as_ref()
            .unwrap()
            .as_ref()
            .unwrap()
            .face;
        let position = face.position_mm / face.length_mm;
        let response = [(
            COLUMN,
            MemberForces {
                at: vec![(0.5, force)],
            },
        )];
        let report = run_member_design_checks(
            &model,
            &response,
            &[],
            &MemberDesignCheckOptions {
                rc_column_face_forces: &face_forces,
                ..Default::default()
            },
        )
        .unwrap();
        let skipped: Vec<_> = report
            .member_checks
            .iter()
            .filter_map(|(id, xi, row)| {
                (*id == COLUMN
                    && matches!(row,CheckOutcome::Skipped{reason} if reason.contains("1/25未満")))
                .then_some(*xi)
            })
            .collect();
        assert_eq!(skipped, [position], "{:?}", report.member_checks);
    }
}

#[test]
fn slenderness_requires_support_beyond_the_attached_girder_faces() {
    let mut model = yielding_head_model();
    for node in &mut model.nodes[1..] {
        node.coord[2] = 8000.0;
    }
    let adjacency = sepika_core::adjacency::NodeAdjacency::primary_frame(&model);
    let face = sepika_core::face_distance::rc_column_girder_faces(
        &model,
        &model.elements[COLUMN.index()],
        &adjacency,
    )
    .unwrap();
    assert!(matches!(&face.ends[1], Some(Ok(_))), "{:?}", face.ends);
    let response = [(
        COLUMN,
        MemberForces {
            at: vec![(0.5, [-100_000.0, 10_000.0, 0.0, 0.0, 0.0, 0.0])],
        },
    )];
    let check = |model: &Model| {
        run_member_design_checks(model, &response, &[], &MemberDesignCheckOptions::default())
            .unwrap()
            .member_checks
            .into_iter()
            .filter(|(id, _, _)| *id == COLUMN)
            .collect::<Vec<_>>()
    };
    let unanchored = check(&model);
    assert!(unanchored.iter().any(|(_, _, row)| matches!(row, CheckOutcome::Skipped {reason} if reason.contains("細長さは別途照査"))), "{unanchored:?}");
    assert!(unanchored.iter().any(|(_, pos, row)| *pos == 0.5 && matches!(row, CheckOutcome::Checked(result) if result.components.iter().any(|part| part.kind == CheckKind::Shear))), "{unanchored:?}");
    let mut hanging = model.clone();
    for joint in [NodeId(2), NodeId(3)] {
        fixture::add_column_above(&mut hanging, joint, ElementKind::Beam);
    }
    let hanging_rows = check(&hanging);
    assert!(hanging_rows.iter().any(|(_, _, row)| matches!(row, CheckOutcome::Skipped {reason} if reason.contains("細長さは別途照査"))), "{hanging_rows:?}");
    for node in &mut hanging.nodes[model.nodes.len()..] {
        node.restraint = sepika_core::dof::Dof6Mask::FIXED;
    }
    let indirect = check(&hanging);
    assert!(indirect.iter().any(|(_, _, row)| matches!(row, CheckOutcome::Skipped {reason} if reason.contains("細長さは別途照査"))), "{indirect:?}");
    for node in &mut model.nodes[2..] {
        node.restraint = sepika_core::dof::Dof6Mask::PINNED;
    }
    let anchored = check(&model);
    assert!(!anchored.iter().any(|(_, _, row)| matches!(row, CheckOutcome::Skipped {reason} if reason.contains("細長さは別途照査"))), "{anchored:?}");
    assert!(anchored.iter().any(|(_, pos, row)| *pos == 0.5 && matches!(row, CheckOutcome::Checked(result) if result.components.iter().any(|part| part.kind == CheckKind::AxialBending && part.detail.contains("告示第433号")))), "{anchored:?}");
}

#[test]
fn minimum_does_not_switch_the_direction_with_an_independent_girder_input_error() {
    let mut model = fixture::column_with_girder(column::column_model(false, 0.0));
    model.elements[COLUMN.index()].rigid_zone.face_i = None;
    let forces = [-100_000.0, 1_000_000.0, 300_000.0, 0.0, 0.0, 0.0];
    let rows = check(&model, QdMethod::Min, Some(forces[0]), forces);
    let shear = shear_component(&rows).unwrap_or_else(|| panic!("{rows:?}"));
    assert_near(shear.ratio, 450_000.0 / 214_801.725_030_993, 1e-12);
    assert!(shear.detail.contains("式(15.9)"), "{shear:?}");
    assert!(
        rows.iter()
            .any(|row| matches!(row, CheckOutcome::Skipped { reason }
        if reason.contains("Qy 方向") && reason.contains("主筋材料"))),
        "{rows:?}"
    );
}
#[test]
fn qd1_issue1970_does_not_use_rebar_of_a_girder_excluded_by_its_axis() {
    let mut model = fixture::column_with_girder(column::column_model(false, 0.0));
    model.elements[fixture::GIRDER.index()]
        .local_axis
        .ref_vector = [0.0, 1.0, 0.0];
    assert_qd1_shear_ratio(
        &model,
        reference::THREE_BAR_COLUMN_ENDS_QD1_N / reference::COLUMN_ALLOWABLE_SHEAR_N,
    );
}

#[test]
fn qd1_issue1970_retains_an_inclined_column_in_the_same_bending_plane() {
    let mut model = yielding_head_model();
    model.elements.pop();
    model.nodes.pop();
    for (foot_x, column_ref, girder_far, girder_ref) in [
        (
            -1000.0,
            [1.0, 0.0, 0.0],
            [4000.0, 0.0, 1500.0],
            [0.0, 0.0, 1.0],
        ),
        (
            -1125.0,
            [1.0, 1.0, 0.0],
            [1200.0, -1200.0, 4700.0],
            [3.0, 0.0, 4.0],
        ),
    ] {
        model.nodes[0].coord[0] = foot_x;
        model.elements[COLUMN.index()].local_axis.ref_vector = column_ref;
        model.nodes[2].coord = girder_far;
        model.elements[fixture::GIRDER.index()]
            .local_axis
            .ref_vector = girder_ref;
        let [strong, _] = column_qd1_by_direction(&model, [-100_000.0; 2], 1500.0);
        assert_near(strong, reference::TWO_HEAD_GIRDERS_HALF_QD1_N, 1e-6);
    }
}

#[test]
fn qd1_keeps_the_planar_mechanisms_after_rotating_the_frame_off_global_axes() {
    for (x_direction, y_direction, scale) in [(3.0, 4.0, 5.0), (3.0, 1.0, 4.0)] {
        for (head_bars, expected_n) in [
            (2, reference::TWO_HEAD_GIRDERS_HALF_QD1_N),
            (4, reference::REVERSIBLE_THREE_BAR_FOOT_QD1_N),
        ] {
            let mut model = fixture::column_with_reversible_girders(
                column::column_model(false, 0.0),
                head_bars,
                3,
            );
            for node in &mut model.nodes {
                let [x, y, z] = node.coord;
                node.coord = [
                    (x_direction * x - y_direction * y) / scale,
                    (y_direction * x + x_direction * y) / scale,
                    z,
                ];
            }
            for elem in &mut model.elements {
                if elem.section == Some(SectionId(0)) {
                    elem.local_axis.ref_vector = [x_direction, y_direction, 0.0];
                }
            }
            for girder in [1, 5, 6, 7] {
                model.elements[girder].local_axis.ref_vector = [x_direction, y_direction, 1.0];
            }
            assert_qd1_shear_ratio(&model, expected_n / reference::COLUMN_ALLOWABLE_SHEAR_N);
        }
    }
}

#[test]
fn qd1_new_head_yield_requires_concrete_base_material() {
    for (column_bars, expected_n) in [(3, 227_114.990_935_399), (4, 208_303.442_920_260)] {
        let mut model =
            fixture::column_with_reversible_girders(column::column_model(false, 0.0), 2, 4);
        let Some(SectionShape::RcColumnRect { rebar, .. }) = &mut model.sections[0].shape else {
            unreachable!();
        };
        rebar.x = vec![column_bars];
        rebar.y = vec![column_bars];
        model.sections[GIRDER_SECTION.index()].material = Some(fixture::WRONG_REBAR);
        assert_qd1_shear_ratio(&model, expected_n / reference::COLUMN_ALLOWABLE_SHEAR_N);
    }
}

#[test]
fn qd1_excludes_foot_girder_yield_if_a_girder_section_is_rotated() {
    let mut model = fixture::column_with_reversible_girders(column::column_model(false, 0.0), 2, 1);
    model.elements[6].local_axis.ref_vector = [0.0, 1.0, 0.0];
    assert_qd1_shear_ratio(
        &model,
        reference::TWO_HEAD_GIRDERS_HALF_QD1_N / reference::COLUMN_ALLOWABLE_SHEAR_N,
    );
}

#[test]
fn qd1_excludes_foot_girder_yield_unless_the_continuation_and_beam_pair_are_confirmed() {
    let lower = 4;
    let left = 7;
    for variant in 0..10 {
        let mut model =
            fixture::column_with_reversible_girders(column::column_model(false, 0.0), 2, 1);
        match variant {
            0 => {
                let mut separate = model.nodes[0].clone();
                separate.id = NodeId(model.nodes.len() as u32);
                model.elements[lower].nodes[1] = separate.id;
                model.nodes.push(separate);
            }
            1 => model.nodes[5].coord[0] = 100.0,
            2 => model.elements[lower].end_offsets_mm[1][0] = 100.0,
            3 => model.elements[lower].end_cond[1] = EndCondition::Pinned,
            4 => model.nodes[0].restraint = Dof6Mask::FIXED,
            5 => model.nodes[1].support_spring = Some([0.0, 0.0, 0.0, 0.0, 1000.0, 0.0]),
            6 => model.constraints.push(Constraint::RigidLink {
                master: NodeId(0),
                slaves: vec![NodeId(7)],
                dofs: Dof6Mask::FIXED,
            }),
            7 => model.elements[left].end_cond[1] = EndCondition::Pinned,
            8 => model.nodes[8].coord[2] = 100.0,
            9 => {
                model.nodes[8].restraint = Dof6Mask::FREE;
                model.elements.pop();
                model.nodes.pop();
            }
            _ => unreachable!(),
        }
        assert_qd1_shear_ratio(
            &model,
            reference::TWO_HEAD_GIRDERS_HALF_QD1_N / reference::COLUMN_ALLOWABLE_SHEAR_N,
        );
    }
}

#[test]
fn qd1_excludes_foot_girder_yield_with_another_skew_or_orthogonal_girder() {
    for x in [750.0, 0.0] {
        let mut model =
            fixture::column_with_reversible_girders(column::column_model(false, 0.0), 2, 1);
        model.girder_torsion = GirderTorsionMode::Keep;
        let mut far = model.nodes[0].clone();
        far.id = NodeId(model.nodes.len() as u32);
        far.coord = [x, 4000.0, 0.0];
        far.restraint = Dof6Mask::FIXED;
        let mut girder = model.elements[6].clone();
        girder.id = ElemId(model.elements.len() as u32);
        girder.nodes[1] = far.id;
        model.elements.push(girder);
        model.nodes.push(far);

        assert_qd1_shear_ratio(
            &model,
            reference::TWO_HEAD_GIRDERS_HALF_QD1_N / reference::COLUMN_ALLOWABLE_SHEAR_N,
        );
    }
}

#[test]
fn qd1_excludes_foot_girder_yield_when_a_rigid_link_restrains_rotation_to_ground() {
    let mut model = fixture::column_with_reversible_girders(column::column_model(false, 0.0), 2, 1);
    let mut rotation = Dof6Mask::FREE;
    rotation.set_fixed(Dof::Ry);
    model.constraints.push(Constraint::RigidLink {
        master: NodeId(5),
        slaves: vec![NodeId(0)],
        dofs: rotation,
    });

    assert_qd1_shear_ratio(
        &model,
        reference::TWO_HEAD_GIRDERS_HALF_QD1_N / reference::COLUMN_ALLOWABLE_SHEAR_N,
    );
}

#[test]
fn qd1_excludes_foot_girder_yield_if_an_rc_shape_has_a_nonconcrete_base_material() {
    for member in [3, 4, 6] {
        let mut model =
            fixture::column_with_reversible_girders(column::column_model(false, 0.0), 2, 1);
        let section = model.elements[member].section.unwrap();
        let mut nonconcrete = model.sections[section.index()].clone();
        nonconcrete.id = SectionId(model.sections.len() as u32);
        nonconcrete.name = "主材料が鋼材の断面".into();
        nonconcrete.material = Some(fixture::WRONG_REBAR);
        model.elements[member].section = Some(nonconcrete.id);
        model.sections.push(nonconcrete);

        assert_qd1_shear_ratio(
            &model,
            reference::TWO_HEAD_GIRDERS_HALF_QD1_N / reference::COLUMN_ALLOWABLE_SHEAR_N,
        );
    }
}

#[test]
fn qd1_excludes_foot_girder_yield_at_wall_plate_before_and_after_expansion() {
    let mut model = fixture::column_with_reversible_girders(column::column_model(false, 0.0), 2, 1);
    fixture::add_wall_below_reversible_column(&mut model);
    assert!(model
        .elements
        .iter()
        .all(|elem| elem.kind != ElementKind::Wall));
    let (expanded, _, report) = sepika_core::wall_expand::expand_wall_elements(&model);
    assert_eq!(report.generated, 1);
    for model in [&model, &expanded] {
        assert_qd1_shear_ratio(
            model,
            reference::TWO_HEAD_GIRDERS_HALF_QD1_N / reference::COLUMN_ALLOWABLE_SHEAR_N,
        );
    }
}

#[test]
fn qd1_excludes_foot_girder_yield_when_a_brace_has_offset_at_the_column_foot() {
    let mut model = fixture::column_with_reversible_girders(column::column_model(false, 0.0), 2, 1);
    let section = SectionId(model.sections.len() as u32);
    let mut brace_section = SectionShape::SteelH {
        height: 250.0,
        width: 125.0,
        web_thick: 6.0,
        flange_thick: 9.0,
        root_r: Some(8.0),
    }
    .to_section(section, "柱脚のブレース".into());
    brace_section.frame_use = Some(FrameSectionUse::Brace);
    brace_section.material = Some(fixture::WRONG_REBAR);
    model.sections.push(brace_section);

    let mut brace = model.elements[COLUMN.index()].clone();
    brace.id = ElemId(model.elements.len() as u32);
    brace.kind = ElementKind::Brace;
    brace.nodes = [NodeId(9), NodeId(0)].into_iter().collect();
    brace.end_cond = [EndCondition::Pinned; 2];
    brace.section = Some(section);
    model.elements.push(brace);

    for (offsets, expected_n) in [
        ([[0.0; 3]; 2], reference::REVERSIBLE_ONE_BAR_FOOT_QD1_N),
        (
            [[0.0, 0.0, 100.0], [0.0; 3]],
            reference::REVERSIBLE_ONE_BAR_FOOT_QD1_N,
        ),
        (
            [[0.0; 3], [0.0, 0.0, 100.0]],
            reference::TWO_HEAD_GIRDERS_HALF_QD1_N,
        ),
    ] {
        model.elements.last_mut().unwrap().end_offsets_mm = offsets;
        assert_qd1_shear_ratio(&model, expected_n / reference::COLUMN_ALLOWABLE_SHEAR_N);
    }
}

fn paired_girders(head: [[u32; 2]; 2], foot: [[u32; 2]; 2]) -> Model {
    let mut model = fixture::column_for_head_axis_comparison(column::column_model(false, 0.0));
    // 梁せい600 mmの上下の実材端面間を1,500 mmとする。
    for node in &mut model.nodes {
        if node.coord[2] == 1500.0 {
            node.coord[2] = 2100.0;
        }
    }
    model.stories[1].elevation = Some(2100.0);
    let Some(SectionShape::RcColumnRect { rebar, .. }) = &mut model.sections[0].shape else {
        unreachable!()
    };
    rebar.x = vec![4];
    rebar.y = vec![4];
    for (girder, [top, bottom]) in [5, 1, 7, 6].into_iter().zip(head.into_iter().chain(foot)) {
        let mut section = model.sections[2].clone();
        section.id = SectionId(model.sections.len() as u32);
        let Some(SectionShape::RcBeamRect { rebar, .. }) = &mut section.shape else {
            unreachable!()
        };
        rebar.top = vec![top];
        rebar.bottom = vec![bottom];
        model.elements[girder].section = Some(section.id);
        model.sections.push(section);
    }
    model
}

fn assert_checked_qd1(model: &Model, expected_kn: f64) {
    model.validate().unwrap();
    for qy in [-1000.0, 1000.0] {
        let rows = check(
            model,
            QdMethod::Qd1,
            Some(-100_000.0),
            [-100_000.0, qy, 0.0, 0.0, 0.0, 0.0],
        );
        let [CheckOutcome::Checked(result)] = &rows[..] else {
            panic!("{rows:?}");
        };
        let shear = shear_component(&rows).unwrap();
        assert!(shear.detail.contains("QAy=270029.5 N"), "{shear:?}");
        assert_near(
            shear.ratio * reference::COLUMN_ALLOWABLE_SHEAR_N / 1000.0,
            expected_kn,
            1e-6,
        );
        assert_eq!(
            result.ok(),
            expected_kn * 1000.0 <= reference::COLUMN_ALLOWABLE_SHEAR_N,
            "{result:?}"
        );
    }
}

#[test]
fn qd1_pairs_opposite_tension_faces_before_comparing_the_end_mechanisms() {
    // 各梁の上端・下端の本数。柱My=217.288602 kN·m、梁主筋1本あたり47.583281 kN·m。
    for (head, foot, expected_kn) in [
        ([[2, 2]; 2], [[5, 5]; 2], 208.303443),
        ([[4, 3]; 2], [[5, 5]; 2], 255.886724),
        ([[4, 2], [1, 3]], [[5, 5]; 2], 255.886724),
        ([[4, 1]; 2], [[3, 3]; 2], 224.164537),
        ([[4, 1]; 2], [[2, 2]; 2], 208.303443),
        ([[4, 1], [1, 4]], [[1, 4], [4, 1]], 271.747818),
    ] {
        assert_checked_qd1(&paired_girders(head, foot), expected_kn);
    }
}

#[test]
fn qd1_tracks_physical_tension_faces_when_reversing_members_and_sections() {
    for (head, foot, right) in [([[4, 1]; 2], [[5, 5]; 2], 1), ([[5, 5]; 2], [[4, 1]; 2], 6)] {
        let mut model = paired_girders(head, foot);
        assert_checked_qd1(&model, 224.164537);
        model.elements[right].nodes.swap(0, 1);
        model.elements[0].nodes.swap(0, 1);
        assert_checked_qd1(&model, 224.164537);
        model.elements[right].local_axis.ref_vector = [0.0, 0.0, -1.0];
        assert_checked_qd1(&model, 271.747818);
        let section = model.elements[right].section.unwrap();
        let Some(SectionShape::RcBeamRect { rebar, .. }) =
            &mut model.sections[section.index()].shape
        else {
            unreachable!()
        };
        std::mem::swap(&mut rebar.top, &mut rebar.bottom);
        assert_checked_qd1(&model, 224.164537);
    }
}

#[test]
fn qd1_pairing_does_not_waive_the_concrete_requirement_when_individual_maxima_exceed_column_yield()
{
    let mut model = paired_girders([[3, 1]; 2], [[5, 5]; 2]);
    assert_checked_qd1(&model, 208.303443);
    let section = model.elements[1].section.unwrap();
    model.sections[section.index()].material = Some(fixture::WRONG_REBAR);
    assert_strong_qd1_demand(&model, reference::FOUR_BAR_COLUMN_ENDS_QD1_N);
}

#[test]
fn qd1_does_not_pair_girders_on_the_same_side_or_select_two_out_of_three() {
    let mut same_side = paired_girders([[2, 1], [1, 2]], [[5, 5]; 2]);
    same_side.nodes[6].coord = [3000.0, 0.0, 3000.0];
    let mut three = paired_girders([[2, 1]; 2], [[5, 5]; 2]);
    three.nodes[3].coord = [3000.0, 0.0, 3000.0];
    three.elements[2].section = three.elements[1].section;
    // 同一構面の傾斜梁を含む。各梁の上下の最大値を合計するとそれぞれ4本分、6本分。
    assert_strong_qd1_demand(&same_side, 208_303.442_920_260);
    assert_strong_qd1_demand(&three, 240_025.630_364_887);
}

#[test]
fn qd1_distinguishes_a_single_head_girder_from_missing_opposite_strength() {
    let mut model = paired_girders([[1, 2], [1, 4]], [[5, 5]; 2]);
    let left = model.elements[5].section.unwrap();
    let material = &mut model.materials[fixture::WRONG_REBAR.index()];
    material.category = sepika_core::model::MaterialCategory::Rebar;
    material.fy = None;
    model.sections[left.index()].rebar_material = Some(material.id);
    assert_checked_qd1(&model, 289.718136);
    model.elements.swap_remove(5);
    model.elements[5].id = ElemId(5);
    assert_checked_qd1(&model, 208.303443);
    model.elements[3].nodes[0] = NodeId(2);
    model.nodes[4].coord[0] = model.nodes[2].coord[0];
    assert_checked_qd1(&model, 271.747818);
}

#[test]
fn qd1_excludes_foot_yield_at_a_support_or_without_a_confirmed_upper_column() {
    let mut model = paired_girders([[5, 5]; 2], [[2, 2]; 2]);
    assert_checked_qd1(&model, 208.303443);
    model.nodes[0].restraint = Dof6Mask::FIXED;
    assert_checked_qd1(&model, 289.718136);
    model.elements.swap_remove(4);
    model.elements[4].id = ElemId(4);
    assert_checked_qd1(&model, 289.718136);
    for (bars, terminal_kn) in [([5, 5], 289.718136), ([2, 1], 240.025630)] {
        let mut model = paired_girders([bars; 2], [[2, 2]; 2]);
        model.elements[3].nodes[0] = NodeId(2);
        model.nodes[4].coord[0] = model.nodes[2].coord[0];
        assert_checked_qd1(&model, terminal_kn);
        model.constraints.push(Constraint::RigidLink {
            master: NodeId(1),
            slaves: vec![NodeId(2)],
            dofs: Dof6Mask::FIXED,
        });
        assert_checked_qd1(&model, 289.718136);
    }
}

#[test]
fn qd1_sloped_fiber_girder_contributes_without_counting_as_upper_column() {
    let mut model = yielding_head_model();
    fixture::add_column_above(&mut model, NodeId(1), ElementKind::Beam);
    let top = model.nodes.last_mut().unwrap();
    top.coord[0] = 3000.0;
    let mut section = model.sections[GIRDER_SECTION.index()].clone();
    section.id = SectionId(2);
    let Some(SectionShape::RcBeamRect { rebar, .. }) = &mut section.shape else {
        unreachable!();
    };
    rebar.top = vec![1];
    rebar.bottom = vec![1];
    let sloped_girder = model.elements.last_mut().unwrap();
    sloped_girder.section = Some(section.id);
    sloped_girder.local_axis.ref_vector = [0.0, 0.0, 1.0];
    model.sections.push(section);
    // 柱頭は終端で、斜めの大梁は主筋が半数なので平梁の半分を寄与する。
    assert_qd1_shear_ratio(&model, 0.7729675715693718);
}

fn assert_analyzed_column_qd1(mut model: Model, expected_qd1_n: f64, expected_pass: bool) {
    apply_auto_rigid_zones(&mut model, &RigidZoneRule::default());
    assert_eq!(
        model.elements[COLUMN.index()]
            .rigid_zone
            .clear_span_from(1700.0),
        Some(1400.0)
    );
    let [dead, live, seismic] =
        [0, 1, 2].map(|id| linear_static_once(&model, LoadCaseId(id)).unwrap());
    let gravity = superpose_static(&[(&dead, 1.0), (&live, 1.0)]).unwrap();
    let short = superpose_static(&[(&gravity, 1.0), (&seismic, 1.0)]).unwrap();
    let column_forces = short
        .member_forces
        .iter()
        .find(|(id, _)| *id == COLUMN)
        .unwrap();
    for (_, force) in &column_forces.1.at {
        assert!((force[0] + 200_000.0).abs() < 1e-6, "{force:?}");
        assert!((force[1].abs() - 1000.0).abs() < 1e-6, "{force:?}");
    }
    let report = run_member_design_checks(
        &model,
        std::slice::from_ref(column_forces),
        &short.panel_moments,
        &MemberDesignCheckOptions {
            term: LoadTerm::Short,
            qd_method: QdMethod::Qd1,
            long_member_forces: Some(&gravity.member_forces),
            rc_column_face_forces: &short.rc_column_face_forces,
            rc_column_gravity_face_forces: &gravity.rc_column_face_forces,
            ..Default::default()
        },
    )
    .unwrap();
    let column_checks = report
        .member_checks
        .iter()
        .filter(|(id, _, _)| *id == COLUMN)
        .filter(|(_, _, row)| !matches!(row, CheckOutcome::Skipped {reason} if reason.contains("細長さは別途照査")))
        .collect::<Vec<_>>();
    assert_eq!(column_checks.len(), 3);
    let unclassified = model.elements.iter().any(|element| {
        model
            .element_section(element)
            .is_some_and(|section| section.frame_use.is_none())
    });
    for (_, pos, row) in column_checks {
        if unclassified && *pos > 0.5 {
            assert!(
                matches!(row, CheckOutcome::Skipped { reason } if reason.contains("断面・用途が未確認です")),
                "{row:?}"
            );
            continue;
        }
        let CheckOutcome::Checked(result) = row else {
            panic!("{row:?}");
        };
        let shear = result
            .components
            .iter()
            .find(|c| c.kind == CheckKind::Shear)
            .unwrap();
        assert!(shear.detail.contains("QAy=270029.5 N"), "{shear:?}");
        let expected_ratio = expected_qd1_n / reference::COLUMN_ALLOWABLE_SHEAR_N;
        let qd1_n = shear.ratio * reference::COLUMN_ALLOWABLE_SHEAR_N;
        assert!(
            (qd1_n - expected_qd1_n).abs() < 1e-6,
            "QD1={qd1_n} N, 期待値={expected_qd1_n} N"
        );
        assert!((shear.ratio - expected_ratio).abs() < 1e-12, "{shear:?}");
        assert_eq!(result.ok(), expected_pass, "{result:?}");
    }
}

#[test]
fn qd1_counts_both_opposing_girders() {
    let mut model = fixture::column_with_opposing_head_girders(
        column::column_model(false, 0.0),
        ElementKind::Beam,
    );
    model.validate().unwrap();
    assert_analyzed_column_qd1(model.clone(), reference::TWO_GIRDER_QD1_N, false);

    fixture::add_column_above(&mut model, NodeId(1), ElementKind::Beam);
    model.validate().unwrap();
    assert_analyzed_column_qd1(model, reference::CONTINUOUS_TWO_GIRDER_QD1_N, true);
}

fn short_column_with_single_girder() -> Model {
    let mut model = yielding_head_model();
    model.elements.pop();
    model.nodes.pop();
    for node in &mut model.nodes[1..] {
        node.coord[2] = 1200.0;
    }
    model.stories[1].elevation = Some(1200.0);
    model.nodes[2].restraint = Dof6Mask::FIXED;
    model.girder_torsion = GirderTorsionMode::Keep;
    model.load_cases[0].nodal = vec![NodalLoad::manual(
        NodeId(1),
        [1_000.0, 0.0, -100_000.0, 0.0, 0.0, 0.0],
    )];
    model
}

fn assert_near(actual: f64, expected: f64, tol: f64) {
    assert!(
        (actual - expected).abs() <= tol,
        "結果={actual}, 期待値={expected}"
    );
}

fn column_qd1_by_direction(model: &Model, n: [f64; 2], clear_height_mm: f64) -> [f64; 2] {
    let sum = compute_column_mechanism_sum_my(
        model,
        &ColumnMechanismTopology::new(model),
        &model.elements[COLUMN.index()],
        n[0],
        n[1],
        n[0],
        n[1],
        1.0,
    )
    .unwrap();
    [sum.qy, sum.qz].map(|moment| moment.unwrap().unwrap() / clear_height_mm)
}

#[test]
fn qd1_short_column_uses_the_girder_face_for_both_connection_types() {
    // 節点平衡と曲げ・せん断たわみから求めた軸力・梁端曲げを使う独立計算。
    for (condition, n, m, qd1, ratio, pass) in [
        (
            EndCondition::Pinned,
            -99_875.610_048,
            0.0,
            [283_833.701_898, 189_222.467_932],
            1.401_494_710_905,
            false,
        ),
        (
            EndCondition::Fixed,
            -99_603.727_165,
            737_683.966,
            [221_156.702_790, 189_134.978_905],
            1.174_012_787_080,
            false,
        ),
    ] {
        for connected_end in [0, 1] {
            let mut model = short_column_with_single_girder();
            let girder = &mut model.elements[fixture::GIRDER.index()];
            if connected_end == 1 {
                girder.nodes.swap(0, 1);
            }
            girder.end_cond[connected_end] = condition;
            model.validate().unwrap();
            let solved = linear_static_once(&model, LoadCaseId(0)).unwrap();
            let forces_at = |id| {
                &solved
                    .member_forces
                    .iter()
                    .find(|(elem, _)| *elem == id)
                    .unwrap()
                    .1
                    .at
            };
            let girder_at = forces_at(fixture::GIRDER);
            let (xi, girder_force) = if connected_end == 0 {
                girder_at.first().unwrap()
            } else {
                girder_at.last().unwrap()
            };
            assert_eq!(*xi, connected_end as f64);
            assert_near(girder_force[5].abs(), m, 1e-3);
            let column_at = forces_at(COLUMN);
            let axial = [column_at[0].1[0], column_at.last().unwrap().1[0]];
            for axial_n in axial {
                assert_near(axial_n, n, 1e-6);
            }
            for (actual, expected) in column_qd1_by_direction(&model, axial, 1200.0)
                .into_iter()
                .zip(qd1)
            {
                assert_near(actual, expected, 1e-6);
            }
            let report = run_member_design_checks(
                &model,
                &solved.member_forces,
                &solved.panel_moments,
                &MemberDesignCheckOptions {
                    term: LoadTerm::Short,
                    qd_method: QdMethod::Qd1,
                    long_member_forces: Some(&solved.member_forces),
                    rc_column_face_forces: &solved.rc_column_face_forces,
                    rc_column_gravity_face_forces: &solved.rc_column_face_forces,
                    ..Default::default()
                },
            )
            .unwrap();
            let column_checks: Vec<_> = report
                .member_checks
                .iter()
                .filter(|(elem, _, _)| *elem == COLUMN)
                .filter(|(_, _, row)| !matches!(row, CheckOutcome::Skipped {reason} if reason.contains("細長さは別途照査")))
                .collect();
            assert_eq!(column_checks.len(), 3);
            for (_, _, outcome) in column_checks {
                let CheckOutcome::Checked(result) = outcome else {
                    panic!("{outcome:?}");
                };
                let shear = result
                    .components
                    .iter()
                    .find(|c| c.kind == CheckKind::Shear)
                    .unwrap();
                assert_near(shear.ratio, ratio, 1e-12);
                assert_eq!(result.ok(), pass, "{result:?}");
            }
        }
    }
}

#[test]
fn qd1_uses_only_opposing_girders_that_transfer_bending_at_the_column() {
    use reference::{BOTH_COLUMN_ENDS_QD1_N, ONE_GIRDER_QD1_N, TWO_GIRDER_QD1_N};
    {
        let mut model = fixture::column_with_opposing_head_girders(
            column::column_model(false, 0.0),
            ElementKind::Beam,
        );
        let i = fixture::GIRDER.index();
        let j = ElemId(3).index();
        for (i_ends, j_ends, expected) in [
            (
                [EndCondition::Fixed; 2],
                [EndCondition::Fixed; 2],
                TWO_GIRDER_QD1_N,
            ),
            (
                [EndCondition::Fixed, EndCondition::Pinned],
                [EndCondition::Pinned, EndCondition::Fixed],
                TWO_GIRDER_QD1_N,
            ),
            (
                [EndCondition::Pinned, EndCondition::Fixed],
                [EndCondition::Fixed; 2],
                ONE_GIRDER_QD1_N,
            ),
            (
                [EndCondition::Fixed; 2],
                [EndCondition::Fixed, EndCondition::Pinned],
                ONE_GIRDER_QD1_N,
            ),
            (
                [
                    EndCondition::SemiRigid { k_theta: 0.0 },
                    EndCondition::Fixed,
                ],
                [EndCondition::Fixed, EndCondition::Pinned],
                BOTH_COLUMN_ENDS_QD1_N,
            ),
            (
                [EndCondition::Fixed; 2],
                [
                    EndCondition::Fixed,
                    EndCondition::SemiRigid { k_theta: 1e8 },
                ],
                BOTH_COLUMN_ENDS_QD1_N,
            ),
        ] {
            model.elements[i].end_cond = i_ends;
            model.elements[j].end_cond = j_ends;
            model.validate().unwrap();
            let [strong, weak] = column_qd1_by_direction(&model, [-200_000.0; 2], 1400.0);
            assert_near(strong, expected, 1e-6);
            assert_near(weak, 162_630.279_382_081, 1e-6);
        }
    }
}

#[test]
fn qd1_accounts_for_the_analytical_rigid_zone_at_the_connected_end() {
    use reference::{BOTH_COLUMN_ENDS_QD1_N, ONE_GIRDER_QD1_N, TWO_GIRDER_QD1_N};
    let mut model = fixture::column_with_opposing_head_girders(
        column::column_model(false, 0.0),
        ElementKind::Beam,
    );
    for (kind, id, end) in [
        (ElementKind::Beam, fixture::GIRDER, 0),
        (ElementKind::Beam, fixture::GIRDER, 0),
        (ElementKind::Beam, ElemId(3), 1),
    ] {
        for (condition, lengths_mm, enabled, expected) in [
            (EndCondition::Fixed, [100.0, 0.0], true, TWO_GIRDER_QD1_N),
            (
                EndCondition::Pinned,
                [100.0, 0.0],
                true,
                BOTH_COLUMN_ENDS_QD1_N,
            ),
            (EndCondition::Pinned, [100.0, 0.0], false, ONE_GIRDER_QD1_N),
            (EndCondition::Pinned, [0.0, 100.0], true, ONE_GIRDER_QD1_N),
            (
                EndCondition::Pinned,
                [2000.0, 2000.0],
                true,
                ONE_GIRDER_QD1_N,
            ),
        ] {
            let girder = &mut model.elements[id.index()];
            girder.kind = kind;
            girder.end_cond[end] = condition;
            girder.rigid_zone.length_i = lengths_mm[end];
            girder.rigid_zone.length_j = lengths_mm[1 - end];
            model.stress_cfg.consider_rigid_zones = enabled;
            model.validate().unwrap();
            let [strong, weak] = column_qd1_by_direction(&model, [-200_000.0; 2], 1400.0);
            assert_near(strong, expected, 1e-6);
            assert_near(weak, 162_630.279_382_081, 1e-6);
        }
        let girder = &mut model.elements[id.index()];
        girder.end_cond[end] = EndCondition::Fixed;
        girder.rigid_zone = Default::default();
    }
}

#[test]
fn qd1_accounts_for_rigid_arm_moment_beyond_the_plan_direction_of_a_girder() {
    use reference::{BOTH_COLUMN_ENDS_QD1_N, ONE_GIRDER_QD1_N};

    let mut model = fixture::column_with_opposing_head_girders(
        column::column_model(false, 0.0),
        ElementKind::Beam,
    );
    let girder = fixture::GIRDER.index();
    let far = model.elements[girder].nodes[1].index();
    let head_z_mm = model.nodes[NodeId(1).index()].coord[2];
    let weak_beam_qd1_n = 162_630.279_382_081;
    model.elements[girder].rigid_zone.length_i = 100.0;
    for (condition, unarmed_strong_qd1_n, unarmed_weak_qd1_n) in [
        (EndCondition::Pinned, ONE_GIRDER_QD1_N, weak_beam_qd1_n),
        (
            EndCondition::SemiRigid { k_theta: 1e8 },
            BOTH_COLUMN_ENDS_QD1_N,
            189_308.326_858_618,
        ),
    ] {
        model.elements[girder].end_cond[0] = condition;
        for (rise_mm, enabled, expected) in [
            (0.0, true, [BOTH_COLUMN_ENDS_QD1_N, weak_beam_qd1_n]),
            (1000.0, true, [BOTH_COLUMN_ENDS_QD1_N, 189_308.326_858_618]),
            (1000.0, false, [unarmed_strong_qd1_n, unarmed_weak_qd1_n]),
        ] {
            model.nodes[far].coord[2] = head_z_mm + rise_mm;
            model.stress_cfg.consider_rigid_zones = enabled;
            model.validate().unwrap();
            let qd1 = column_qd1_by_direction(&model, [-200_000.0; 2], 1400.0);
            for (actual, expected) in qd1.into_iter().zip(expected) {
                assert_near(actual, expected, 1e-6);
            }
        }
    }
}

#[test]
fn qd1_keeps_the_orthogonal_girder_only_for_an_exactly_parallel_rigid_arm() {
    let mut model = fixture::column_with_opposing_head_girders(
        column::column_model(false, 0.0),
        ElementKind::Beam,
    );
    model.elements[COLUMN.index()].local_axis.ref_vector = [3500.0, 2300.0, 0.0];
    model.nodes[3].coord[..2].copy_from_slice(&[-2300.0, 3500.0]);
    model.nodes[4].coord[..2].copy_from_slice(&[-3500.0, -2300.0]);
    let girder = &mut model.elements[fixture::GIRDER.index()];
    girder.end_cond[0] = EndCondition::Pinned;
    girder.rigid_zone.length_i = 100.0;
    model.stress_cfg.consider_rigid_zones = true;
    for (xy_mm, weak_qd1_n) in [
        ([3500.0, 2300.0], 162_630.279_382_081),
        ([5250.0, 3450.0], 162_630.279_382_081),
        (
            // 積を f64 で丸めると外積が 0 になる斜交例。
            [
                f64::from_bits(5250.0_f64.to_bits() - 4),
                f64::from_bits(3450.0_f64.to_bits() - 5),
            ],
            189_308.326_858_618,
        ),
    ] {
        model.nodes[2].coord[..2].copy_from_slice(&xy_mm);
        model.validate().unwrap();
        let [strong, weak] = column_qd1_by_direction(&model, [-200_000.0; 2], 1400.0);
        assert_near(strong, reference::BOTH_COLUMN_ENDS_QD1_N, 1e-6);
        assert_near(weak, weak_qd1_n, 1e-6);
    }

    model.elements[COLUMN.index()].local_axis.ref_vector = [1.0, 0.0, 0.0];
    model.nodes[2].coord[..2].copy_from_slice(&[3500.0, 0.0]);
    model.nodes[3].coord[..2].copy_from_slice(&[0.0, 3500.0]);
    model.nodes[4].coord[..2].copy_from_slice(&[-3500.0, 0.0]);
    for (column_y_mm, far_offset_y_mm, weak_qd1_n) in [
        (1e-14, 0.0, 189_308.326_858_618),
        (0.0, 1e-14, 189_308.326_858_618),
        (1e-14, 1e-14, 162_630.279_382_081),
    ] {
        model.nodes[0].coord[1] = column_y_mm;
        model.nodes[1].coord[1] = column_y_mm;
        model.nodes[4].coord[1] = column_y_mm;
        model.elements[fixture::GIRDER.index()].end_offsets_mm[1][1] = far_offset_y_mm;
        model.validate().unwrap();
        let [strong, weak] = column_qd1_by_direction(&model, [-200_000.0; 2], 1400.0);
        assert_near(strong, reference::BOTH_COLUMN_ENDS_QD1_N, 1e-6);
        assert_near(weak, weak_qd1_n, 1e-6);
    }
}

#[test]
fn qd1_uses_both_column_ends_for_an_inclined_column_with_a_pinned_girder_and_rigid_arm() {
    use reference::{BOTH_COLUMN_ENDS_QD1_N, ONE_GIRDER_QD1_N};

    let mut model = fixture::column_with_opposing_head_girders(
        column::column_model(false, 0.0),
        ElementKind::Beam,
    );
    model.elements[COLUMN.index()].local_axis.ref_vector = [3500.0, 2300.0, 0.0];
    model.nodes[0].coord = [-1000.0, 0.0, -3000.0];
    model.nodes[1].coord = [0.0; 3];
    // 単位化済みの柱の局所z軸を4096倍した座標。
    model.nodes[2].coord = [
        -2_212.664_151_288_898,
        3_367.097_621_526_583_7,
        737.554_717_096_299_4,
    ];
    model.nodes[3].coord = [-2760.0, 4200.0, 920.0];
    model.nodes[4].coord = [-3150.0, -2300.0, 1050.0];
    for girder in [2, 3] {
        model.elements[girder].local_axis.ref_vector = [1.0, 0.0, 3.0];
    }
    let girder = &mut model.elements[fixture::GIRDER.index()];
    girder.end_cond[0] = EndCondition::Pinned;
    girder.rigid_zone.length_i = 100.0;
    model.validate().unwrap();
    for (enabled, expected) in [
        (false, [ONE_GIRDER_QD1_N, 162_630.279_382_081]),
        (true, [BOTH_COLUMN_ENDS_QD1_N, 189_308.326_858_618]),
    ] {
        model.stress_cfg.consider_rigid_zones = enabled;
        let qd1 = column_qd1_by_direction(&model, [-200_000.0; 2], 1400.0);
        for (actual, expected) in qd1.into_iter().zip(expected) {
            assert_near(actual, expected, 1e-6);
        }
    }
}

#[test]
fn qd1_uses_column_ends_when_xyz_offsets_make_the_girder_mechanism_uncertain() {
    let mut model = fixture::column_with_opposing_head_girders(
        column::column_model(false, 0.0),
        ElementKind::Beam,
    );
    let i = fixture::GIRDER.index();
    for (condition, offsets, expected_strong, expected_weak) in [
        (
            EndCondition::Pinned,
            [[0.0, 200.0, 0.0]; 2],
            reference::BOTH_COLUMN_ENDS_QD1_N,
            189_308.326_858_618,
        ),
        (
            EndCondition::Fixed,
            [[0.0, 0.0, 200.0], [0.0; 3]],
            reference::BOTH_COLUMN_ENDS_QD1_N,
            189_308.326_858_618,
        ),
        (
            EndCondition::Fixed,
            [[0.0; 3], [-4000.0, 5000.0, 0.0]],
            reference::BOTH_COLUMN_ENDS_QD1_N,
            189_308.326_858_618,
        ),
        (
            EndCondition::Pinned,
            [[0.0; 3], [-4000.0, 5000.0, 0.0]],
            reference::ONE_GIRDER_QD1_N,
            162_630.279_382_081,
        ),
    ] {
        model.elements[i].end_cond[0] = condition;
        model.elements[i].end_offsets_mm = offsets;
        model.validate().unwrap();
        let [strong, weak] = column_qd1_by_direction(&model, [-200_000.0; 2], 1400.0);
        assert_near(strong, expected_strong, 1e-6);
        assert_near(weak, expected_weak, 1e-6);
    }
    model.elements[i].end_offsets_mm = [[0.0; 3]; 2];
    model.elements[i].end_cond[0] = EndCondition::Fixed;
    for end in [0, 1] {
        model.elements[COLUMN.index()].end_offsets_mm = [[0.0; 3]; 2];
        model.elements[COLUMN.index()].end_offsets_mm[end] = [0.0, 100.0, 0.0];
        model.validate().unwrap();
        let [strong, weak] = column_qd1_by_direction(&model, [-200_000.0; 2], 1400.0);
        assert_near(strong, reference::BOTH_COLUMN_ENDS_QD1_N, 1e-6);
        assert_near(weak, 189_308.326_858_618, 1e-6);
    }
}

#[test]
fn pinned_flexible_end_can_transfer_nodal_moment_through_a_rigid_arm_or_xyz_offset() {
    let mut model = short_column_with_single_girder();
    let girder = fixture::GIRDER.index();
    model.elements[girder].end_cond[0] = EndCondition::Pinned;
    model.elements[girder].rigid_zone.length_i = 100.0;
    model.stress_cfg.consider_rigid_zones = true;
    let response_for = |model: &Model, dof, disp_mm| {
        let mut displacement = [0.0; 12];
        displacement[dof] = disp_mm;
        build_behavior(&model.elements[girder], model)
            .frame_load_response(&displacement, &[])
            .unwrap()
            .unwrap()
    };
    let response = response_for(&model, 2, 1.0);
    assert_near(response.flex_face_force_local[5], 0.0, 1e-6);
    assert_near(response.nodal_residual.data[2], 6_176.044_109_486, 1e-6);
    assert_near(response.nodal_residual.data[4], -617_604.410_948_605, 1e-6);
    model.stress_cfg.consider_rigid_zones = false;
    let response = response_for(&model, 2, 1.0);
    assert_near(response.flex_face_force_local[5], 0.0, 1e-6);
    assert_near(response.nodal_residual.data[4], 0.0, 1e-6);
    model.elements[girder].end_offsets_mm = [[0.0, 0.0, 200.0]; 2];
    let response = response_for(&model, 0, 0.01);
    assert_near(response.flex_face_force_local[5], 0.0, 1e-6);
    assert_near(response.nodal_residual.data[0], 10_350.0, 1e-6);
    assert_near(response.nodal_residual.data[4], 2_070_000.0, 1e-6);

    model.elements[girder].end_offsets_mm = [[0.0, 200.0, 0.0]; 2];
    let response = response_for(&model, 2, 1.0);
    assert_near(response.flex_face_force_local[5], 0.0, 1e-6);
    assert_near(response.nodal_residual.data[2], 5_729.064_160_598, 1e-6);
    assert_near(response.nodal_residual.data[3], 1_145_812.832_119_661, 1e-6);

    model.elements[girder].end_offsets_mm[0] = [0.0; 3];
    let response = response_for(&model, 2, 1.0);
    for moment in &response.nodal_residual.data[3..6] {
        assert_near(*moment, 0.0, 1e-6);
    }

    model.elements[girder].end_offsets_mm = [[0.0; 3]; 2];
    model.nodes[2].coord[2] += 1000.0;
    model.stress_cfg.consider_rigid_zones = true;
    let response = response_for(&model, 1, 1.0);
    assert_near(response.flex_face_force_local[4], 0.0, 1e-6);
    assert_near(response.nodal_residual.data[1], 1_424.830_746_940, 1e-6);
    assert_near(response.nodal_residual.data[3], -34_557.221_578_003, 1e-6);
}

#[test]
fn qd1_uses_both_column_ends_if_an_opposing_girder_lacks_yield_strength() {
    let kind = ElementKind::Beam;
    let mut model =
        fixture::column_with_opposing_head_girders(column::column_model(false, 0.0), kind);
    fixture::remove_opposite_girder_yield_strength(&mut model);
    model.validate().unwrap();

    assert_analyzed_column_qd1(model, reference::BOTH_COLUMN_ENDS_QD1_N, false);
}

#[test]
fn linear_analysis_rejects_assigned_section_without_registered_use() {
    let mut model = fixture::column_with_opposing_head_girders(
        column::column_model(false, 0.0),
        ElementKind::Beam,
    );
    let mut section = model.sections[GIRDER_SECTION.index()].clone();
    section.id = SectionId(2);
    section.name = "汎用断面".into();
    section.shape = None;
    section.property_basis = Default::default();
    section.frame_use = None;
    model.elements[3].section = Some(section.id);
    model.sections.push(section);

    let reason = sepika_solver::statics::analysis::Analysis::prepare(&model)
        .err()
        .expect("登録用途を指定していない断面で解析しない")
        .to_string();
    assert!(
        reason.contains("SectionId(2)") && reason.contains("登録断面の用途"),
        "{reason}"
    );
}

#[test]
fn qd1_head_with_unconfirmed_column_connection_uses_column_moment() {
    let mut model = yielding_head_model();
    let mut base_girder = model.elements[fixture::GIRDER.index()].clone();
    let mut far = model.nodes[2].clone();
    far.id = NodeId(4);
    far.coord[2] = 0.0;
    model.nodes.push(far);
    base_girder.id = ElemId(3);
    base_girder.nodes = [NodeId(0), NodeId(4)].into_iter().collect();
    model.elements.push(base_girder);

    let mut offset_base = model.nodes[1].clone();
    offset_base.id = NodeId(5);
    offset_base.coord[0] += 100.0;
    model.nodes.push(offset_base);
    fixture::add_column_above(&mut model, NodeId(5), ElementKind::Beam);
    assert_qd1_shear_ratio(&model, TERMINAL_SHEAR_RATIO);

    for dofs in [Dof6Mask::FREE, Dof6Mask(0b1100_0000)] {
        model.constraints = vec![Constraint::RigidLink {
            master: NodeId(1),
            slaves: vec![NodeId(5)],
            dofs,
        }];
        assert_qd1_shear_ratio(&model, TERMINAL_SHEAR_RATIO);
    }

    let mut rotation_only = Dof6Mask::FREE;
    rotation_only.set_fixed(Dof::Rz);
    for constraint in [
        Constraint::RigidLink {
            master: NodeId(1),
            slaves: vec![NodeId(5)],
            dofs: Dof6Mask::FIXED,
        },
        Constraint::RigidLink {
            master: NodeId(1),
            slaves: vec![NodeId(5)],
            dofs: rotation_only,
        },
        Constraint::Mpc {
            master: NodeId(5),
            terms: vec![(NodeId(1), Dof::Rx, 1.0)],
        },
    ] {
        model.constraints = vec![constraint];
        // 両端柱降伏の QD1=227.114991 kN（強軸）。
        assert_qd1_shear_ratio(&model, 0.8410746938296013);
    }

    for (head_fixed, upper_fixed) in [(true, true), (true, false), (false, true)] {
        model.nodes[1].restraint.set(Dof::Rz, head_fixed);
        model.nodes[5].restraint.set(Dof::Rz, upper_fixed);
        for constraint in [
            Constraint::RigidLink {
                master: NodeId(1),
                slaves: vec![NodeId(5)],
                dofs: rotation_only,
            },
            Constraint::Mpc {
                master: NodeId(5),
                terms: vec![(NodeId(1), Dof::Rz, 1.0)],
            },
        ] {
            model.constraints = vec![constraint];
            assert_qd1_shear_ratio(&model, TERMINAL_SHEAR_RATIO);
        }
    }
}

#[test]
fn qd1_uses_the_explicit_constraint_that_survives_reduction() {
    let mut model = yielding_head_model();
    let head = NodeId(1);
    let girder_end = NodeId(2);
    let upper_base = NodeId(4);
    let mut offset_base = model.nodes[head.index()].clone();
    offset_base.id = upper_base;
    offset_base.coord[0] += 100.0;
    model.nodes.push(offset_base);
    fixture::add_column_above(&mut model, upper_base, ElementKind::Beam);

    let mut dofs = Dof6Mask::FREE;
    dofs.set_fixed(Dof::Ux);
    let link_to_upper_base = |master| Constraint::RigidLink {
        master,
        slaves: vec![upper_base],
        dofs,
    };
    let head_link = link_to_upper_base(head);
    let far_link = link_to_upper_base(girder_end);
    let head_mpc = Constraint::Mpc {
        master: upper_base,
        terms: vec![(head, Dof::Ux, 1.0)],
    };
    for constraints in [
        vec![far_link.clone()],
        vec![head_link.clone(), far_link.clone()],
        vec![far_link.clone(), head_mpc],
        vec![
            Constraint::rigid_diaphragm(StoryId(1), girder_end, vec![upper_base]),
            head_link.clone(),
        ],
    ] {
        model.constraints = constraints;
        assert_qd1_shear_ratio(&model, TERMINAL_SHEAR_RATIO);
    }

    for constraints in [
        vec![far_link, head_link.clone()],
        vec![
            Constraint::rigid_diaphragm(StoryId(1), girder_end, vec![head]),
            head_link,
        ],
    ] {
        model.constraints = constraints;
        assert_qd1_shear_ratio(&model, 0.8410746938296013);
    }
}

#[test]
fn invalid_girder_rebar_category_blocks_only_its_assigned_column_shear_direction() {
    for (kind, girder_xy, axis) in [
        (ElementKind::Beam, [4000.0, 0.0], "Qy"),
        (ElementKind::Beam, [0.0, 4000.0], "Qz"),
        (ElementKind::Beam, [-4000.0, 0.0], "Qy"),
    ] {
        let mut model = fixture::column_with_girder(column::column_model(false, 0.0));
        model.elements[fixture::GIRDER.index()].kind = kind;
        model.nodes[2].coord[..2].copy_from_slice(&girder_xy);
        let demand = [-100_000.0, 1000.0, 1000.0, 0.0, 0.0, 0.0];
        for method in [QdMethod::Qd1, QdMethod::Min] {
            let rows = check(&model, method, Some(demand[0]), demand);
            let reason = rows
                .iter()
                .find_map(|row| match row {
                    CheckOutcome::Skipped { reason } => Some(reason),
                    CheckOutcome::Checked(result) => {
                        assert!(
                            result.components.iter().all(|c| c.ratio > 1.0),
                            "{result:?}"
                        );
                        None
                    }
                })
                .unwrap_or_else(|| panic!("{rows:?}"));
            for expected in [
                &format!("RC柱 ID {} の {axis} 方向", COLUMN.0),
                &format!("大梁 ID {}", fixture::GIRDER.0),
                "断面「接続大梁」",
                "主筋材料「SD345」",
                "材料区分は「鋼材」",
                "断面の主筋に「鉄筋」区分の材料を割り当て",
            ] {
                assert!(reason.contains(expected), "{reason}");
            }
            assert_eq!(reason.matches("方向のせん断検定").count(), 1, "{reason}");
        }

        let qd2 = check(&model, QdMethod::Qd2, Some(demand[0]), demand);
        let non_seismic = check(&model, QdMethod::Qd1, None, demand);
        model.sections[GIRDER_SECTION.index()].rebar_material = Some(REBAR);
        for (method, gravity) in [
            (QdMethod::Qd1, Some(demand[0])),
            (QdMethod::Min, Some(demand[0])),
            (QdMethod::Qd2, Some(demand[0])),
            (QdMethod::Qd1, None),
        ] {
            let rows = check(&model, method, gravity, demand);
            assert!(
                matches!(&rows[..], [CheckOutcome::Checked(result)]
                    if result.components.iter().any(|c| c.kind == CheckKind::Shear && c.ratio > 0.0)),
                "{rows:?}"
            );
            match (method, gravity) {
                (QdMethod::Qd2, _) => assert_eq!(rows, qd2),
                (_, None) => assert_eq!(rows, non_seismic),
                _ => {}
            }
        }
    }
}

#[test]
fn a_pinned_girder_needs_no_yield_strength_and_keeps_other_girder_diagnostics() {
    let mut model = fixture::column_with_opposing_head_girders(
        column::column_model(false, 0.0),
        ElementKind::Beam,
    );
    let opposite = ElemId(3).index();
    fixture::remove_opposite_girder_yield_strength(&mut model);
    model.elements[opposite].end_cond[1] = EndCondition::Pinned;
    let [strong, _] = column_qd1_by_direction(&model, [-200_000.0; 2], 1400.0);
    assert_near(strong, reference::ONE_GIRDER_QD1_N, 1e-6);

    let invalid_section = model.elements[opposite].section.unwrap();
    model.sections[invalid_section.index()].rebar_material = Some(fixture::WRONG_REBAR);
    model.materials[fixture::WRONG_REBAR.index()].category =
        sepika_core::model::MaterialCategory::Steel;
    let demand = [-200_000.0, 1000.0, 1000.0, 0.0, 0.0, 0.0];
    for method in [QdMethod::Qd1, QdMethod::Min] {
        let good = check(&model, method, Some(demand[0]), demand);
        assert!(matches!(&good[..], [CheckOutcome::Checked(_)]), "{good:?}");
    }

    model.elements[fixture::GIRDER.index()].section = Some(invalid_section);
    for method in [QdMethod::Qd1, QdMethod::Min] {
        let rows = check(&model, method, Some(demand[0]), demand);
        let [CheckOutcome::Skipped { reason }] = &rows[..] else {
            panic!("{rows:?}");
        };
        assert!(
            reason.contains("Qy 方向") && reason.contains("大梁 ID 1"),
            "{reason}"
        );
        assert!(!reason.contains("大梁 ID 3"), "{reason}");
    }
}

#[test]
fn invalid_girder_rebar_category_preserves_independent_column_failures() {
    let model = fixture::column_with_girder(column::column_model(false, 0.0));
    let mut repaired = model.clone();
    repaired.sections[GIRDER_SECTION.index()].rebar_material = Some(REBAR);
    for (gravity, demand, failed_kind) in [
        (
            -100_000.0,
            [-100_000.0, 0.0, 0.0, 0.0, 0.0, 600.0e6],
            CheckKind::AxialBending,
        ),
        (
            -2_000_000.0,
            [-2_000_000.0, 0.0, 1_000_000.0, 0.0, 0.0, 0.0],
            CheckKind::Shear,
        ),
    ] {
        let rows = check(&model, QdMethod::Min, Some(gravity), demand);
        let [CheckOutcome::Checked(result), CheckOutcome::Skipped { reason }] = &rows[..] else {
            panic!("{rows:?}");
        };
        assert!(reason.contains("Qy 方向"), "{reason}");
        let failed = result
            .components
            .iter()
            .find(|c| c.kind == failed_kind)
            .unwrap();
        assert!(result
            .components
            .iter()
            .all(|c| c.kind == failed_kind || c.kind == CheckKind::FlexuralBond));
        assert_eq!(failed.kind, failed_kind);
        assert!(failed.ratio > 1.0);
        let rows = check(&repaired, QdMethod::Min, Some(gravity), demand);
        let [CheckOutcome::Checked(result)] = &rows[..] else {
            panic!("{rows:?}");
        };
        let baseline = result
            .components
            .iter()
            .find(|c| c.kind == failed_kind)
            .unwrap();
        assert_eq!(failed.ratio, baseline.ratio);
    }
}

fn isolated_girder(model: &Model) -> Model {
    let mut model = model.clone();
    let mut girder = model.elements[GIRDER.index()].clone();
    girder.id = ElemId(0);
    model.elements = vec![girder];
    for node in &mut model.nodes {
        node.restraint = Dof6Mask::FIXED;
    }
    model
}

fn qd1_rebar_model() -> Model {
    let mut model = yielding_head_model();
    for node in &mut model.nodes[1..] {
        node.coord[2] = 1850.0;
    }
    model.stories[1].elevation = Some(1850.0);
    let Some(SectionShape::RcColumnRect { rebar, .. }) = &mut model.sections[0].shape else {
        unreachable!()
    };
    rebar.x = vec![4];
    rebar.y = vec![4];
    let mut section = model.sections[GIRDER_SECTION.index()].clone();
    section.id = SectionId(2);
    section.rebar_material = Some(fixture::WRONG_REBAR);
    model.elements[GIRDER.index()].section = Some(section.id);
    model.sections.push(section);
    model.materials[fixture::WRONG_REBAR.index()].category =
        sepika_core::model::MaterialCategory::Rebar;
    model
}

fn isolated_girder_report(
    model: &Model,
    with_gravity: bool,
) -> sepika_design_jp::MemberDesignCheckReport {
    let model = isolated_girder(model);
    let member = ElemId(0);
    let q0 = std::collections::HashMap::from([(member, 0.0)]);
    let beam = |f| {
        [(
            member,
            MemberForces {
                at: vec![(0., f), (0.5, f), (1., f)],
            },
        )]
    };
    let gravity = beam([0.; 6]);
    run_member_design_checks(
        &model,
        &beam([0., 1000., 0., 0., 0., 0.]),
        &[],
        &MemberDesignCheckOptions {
            term: LoadTerm::Short,
            qd_method: QdMethod::Qd1,
            long_member_forces: Some(if with_gravity { &gravity } else { &[] }),
            q_simple_by_elem: Some(&q0),
            ..Default::default()
        },
    )
    .unwrap()
}

fn midspan_qd1(report: &sepika_design_jp::MemberDesignCheckReport) -> (f64, f64) {
    let shear = report
        .member_checks
        .iter()
        .filter_map(|(id, x, row)| match row {
            CheckOutcome::Checked(result) => Some((id, x, result)),
            _ => None,
        })
        .chain(
            report
                .rc_section_references
                .iter()
                .map(|(id, x, result)| (id, x, result)),
        )
        .filter(|(id, x, _)| **id == ElemId(0) && **x == 0.5)
        .flat_map(|(_, _, result)| &result.components)
        .find(|c| c.kind == CheckKind::Shear)
        .unwrap_or_else(|| panic!("{:?}", report.member_checks));
    let sepika_design_jp::SectionComparison::RcShear {
        demand_n: [Some(q), _],
        method: [Some(QdMethod::Qd1), _],
        ..
    } = shear.section.as_ref().unwrap().comparison
    else {
        panic!("{shear:?}")
    };
    (q, shear.ratio)
}

#[test]
fn qd1_uses_the_registered_girder_yield_strength_and_warns_for_approved_bars() {
    let mut model = qd1_rebar_model();
    let forces = [-100_000.0, 1000.0, 1000.0, 0.0, 0.0, 0.0];
    for (name, fy, column_n, beam_n) in [
        ("SD345", 345.0, 201_583.977_020, 47_583.281_167),
        ("USD590", 590.0, 245_185.300_576, 81_374.306_923),
        ("USD590A", 590.0, 245_185.300_576, 81_374.306_923),
        (" USD590B ", 590.0, 245_185.300_576, 81_374.306_923),
        ("USD685", 685.0, 262_091.936_241, 94_476.949_563),
        ("USD685A", 685.0, 262_091.936_241, 94_476.949_563),
        ("USD685B", 685.0, 262_091.936_241, 94_476.949_563),
        ("USD685B", 600.0, 246_964.946_435, 82_753.532_464),
    ] {
        let mat = &mut model.materials[fixture::WRONG_REBAR.index()];
        mat.name = name.into();
        mat.fy = Some(fy);
        let approved = name != "SD345";
        mat.approved_rebar.long_term_n_mm2 = approved.then_some(292.5);
        mat.approved_rebar.short_term_n_mm2 = approved.then_some(685.);
        let column = station_report(
            &model,
            QdMethod::Qd1,
            Some(forces[0]),
            forces,
            &[0., 0.5, 1.],
        );
        let (actual, ratio) = midspan_qd1(&column);
        assert_near(actual, column_n, 1e-6);
        assert_near(ratio, column_n / reference::COLUMN_ALLOWABLE_SHEAR_N, 1e-10);
        let beam = isolated_girder_report(&model, true);
        assert_near(midspan_qd1(&beam).0, beam_n, 1e-6);
        for report in [&column, &beam] {
            let warning = report
                .diagnostics
                .iter()
                .find(|d| d.code == "D07048" && d.message.contains("QD1"));
            assert_eq!(warning.is_some(), approved, "{:?}", report.diagnostics);
            if let Some(warning) = warning {
                for text in [
                    name.trim(),
                    "接続大梁",
                    &format!("Fy={fy} N/mm²"),
                    "大臣認定書・指定書",
                    "適用条件",
                ] {
                    assert!(warning.message.contains(text), "{warning:?}");
                }
            }
        }
        if approved {
            assert!(column
                .diagnostics
                .iter()
                .any(|d| d.message.contains("Qy方向") && d.message.contains("接続大梁 ID 1")));
        }
    }
    model.elements[GIRDER.index()].end_cond[0] = EndCondition::Pinned;
    let pinned = station_report(
        &model,
        QdMethod::Qd1,
        Some(forces[0]),
        forces,
        &[0., 0.5, 1.],
    );
    let (q, ratio) = midspan_qd1(&pinned);
    assert_near(q, 280_372.389_737, 1e-6);
    assert!(ratio > 1.);
    assert!(!pinned.diagnostics.iter().any(|d| d.code == "D07048"));
}

#[test]
fn qd1_does_not_substitute_the_approved_allowable_for_missing_yield_strength() {
    let mut model = qd1_rebar_model();
    let mat = &mut model.materials[fixture::WRONG_REBAR.index()];
    mat.name = "USD685B".into();
    mat.approved_rebar.short_term_n_mm2 = Some(685.);
    mat.fy = None;
    let forces = [-100_000., 1000., 1000., 0., 0., 600e6];
    let qd2 = station_report(
        &model,
        QdMethod::Qd2,
        Some(forces[0]),
        forces,
        &[0., 0.5, 1.],
    );
    assert!(!qd2.diagnostics.iter().any(|d| d.code == "D07048"));
    let missing_fy = "大梁 ID 1 の主筋の降伏強度 Fy";
    let shows_missing_fy = |rows: &[(ElemId, f64, CheckOutcome)]| {
        rows.iter().any(|(_, _, row)| match row {
            CheckOutcome::Skipped { reason } => reason.contains(missing_fy),
            CheckOutcome::Checked(result) => result
                .components
                .iter()
                .any(|c| c.detail.contains(missing_fy)),
        })
    };
    assert!(!shows_missing_fy(&qd2.member_checks));
    for fy in [
        None,
        Some(0.),
        Some(-1.),
        Some(f64::NAN),
        Some(f64::INFINITY),
    ] {
        model.materials[fixture::WRONG_REBAR.index()].fy = fy;
        let report = station_report(
            &model,
            QdMethod::Qd1,
            Some(forces[0]),
            forces,
            &[0., 0.5, 1.],
        );
        let (q, ratio) = midspan_qd1(&report);
        assert_near(q, 280_372.389_737, 1e-6);
        assert!(ratio > 1.);
        assert!(report.member_checks.iter().any(|(_, pos, row)| *pos == 0.5 &&
            matches!(row, CheckOutcome::Checked(result) if result.components.iter().any(|c|
                c.kind == CheckKind::Shear && c.detail.contains("Qy方向の柱頭") && c.detail.contains(missing_fy)
                && c.detail.contains("両端柱降伏") && !c.detail.contains("Qz方向の柱頭")))),
            "{:?}", report.member_checks);
    }
    model.materials[fixture::WRONG_REBAR.index()].fy = None;
    let beam = isolated_girder_report(&model, true);
    assert!(
        beam.member_checks.iter().any(
            |(_, _, row)| matches!(row,CheckOutcome::Skipped{reason} if reason.contains("降伏強度"))
        ),
        "{:?}",
        beam.member_checks
    );
    let rows = check(&model, QdMethod::Qd1, Some(forces[0]), forces);
    assert!(rows.iter().any(|row|matches!(row,CheckOutcome::Checked(r) if r.components.iter().any(|c|c.kind==CheckKind::AxialBending&&c.ratio>1.))),"{rows:?}");
    model.elements[GIRDER.index()].end_cond[0] = EndCondition::Pinned;
    let pinned = station_report(
        &model,
        QdMethod::Qd1,
        Some(forces[0]),
        forces,
        &[0., 0.5, 1.],
    );
    assert!(!shows_missing_fy(&pinned.member_checks));
}

#[test]
fn missing_girder_gravity_does_not_report_fy_used_for_qd1() {
    let mut model = qd1_rebar_model();
    let mat = &mut model.materials[fixture::WRONG_REBAR.index()];
    mat.name = "USD685B".into();
    mat.fy = Some(685.);
    mat.approved_rebar.short_term_n_mm2 = Some(685.);
    let report = isolated_girder_report(&model, false);
    assert!(report.member_checks.iter().any(|(_, _, row)| matches!(row, CheckOutcome::Skipped { reason } if reason.contains("重力参照"))), "{:?}", report.member_checks);
    assert!(!report
        .diagnostics
        .iter()
        .any(|d| d.code == "D07048" && d.message.contains("QD1")));
    assert!(report
        .diagnostics
        .iter()
        .any(|d| d.code == "D07048" && d.message.contains("短期用基準強度")));
}

#[test]
fn fy_alone_keeps_qd1_and_its_warning_but_not_the_main_bar_allowable() {
    let mut model = qd1_rebar_model();
    let mat = &mut model.materials[fixture::WRONG_REBAR.index()];
    mat.name = "USD685B".into();
    mat.fy = Some(685.);
    let forces = [-100_000., 1000., 1000., 0., 0., 600e6];
    let column = station_report(
        &model,
        QdMethod::Qd1,
        Some(forces[0]),
        forces,
        &[0., 0.5, 1.],
    );
    let beam = isolated_girder_report(&model, true);
    assert_near(midspan_qd1(&column).0, 262_091.936_241, 1e-6);
    assert_near(midspan_qd1(&beam).0, 94_476.949_563, 1e-6);
    for report in [&column, &beam] {
        assert!(report
            .diagnostics
            .iter()
            .any(|d| d.code == "D07048" && d.message.contains("Fy=685 N/mm²")));
    }
    assert!(column.member_checks.iter().any(|(_,_,row)|matches!(row,CheckOutcome::Checked(r) if r.components.iter().any(|c|c.kind==CheckKind::AxialBending&&c.ratio>1.))));
    assert!(beam.member_checks.iter().any(|(_,_,row)| matches!(row,CheckOutcome::Skipped{reason} if reason.contains("短期用基準強度") && !reason.contains("降伏強度"))));
    assert!(beam
        .rc_section_references
        .iter()
        .all(|(_, _, r)| r.components.iter().all(|c| c.kind != CheckKind::Bending)));
}

#[test]
fn missing_column_head_fy_withholds_qd1_but_keeps_short_term_warnings_and_overload() {
    let mut model = column::column_model(false, 0.);
    model.elements[0].rigid_zone.face_i = Some(0.);
    model.elements[0].rigid_zone.face_j = Some(0.);
    for (grade, name, fy) in [("USD685A", "柱脚", Some(685.)), ("USD685B", "柱頭", None)] {
        let mut mat = model.materials[REBAR.index()].clone();
        mat.id = sepika_core::ids::MaterialId(model.materials.len() as u32);
        mat.name = grade.into();
        mat.fy = fy;
        mat.approved_rebar.short_term_n_mm2 = Some(685.);
        let mut end = model.sections[0].clone();
        end.id = SectionId(model.sections.len() as u32);
        end.name = name.into();
        end.rebar_material = Some(mat.id);
        model.materials.push(mat);
        model.sections.push(end);
    }
    model.set_member_end_sections(COLUMN, [Some(SectionId(1)), Some(SectionId(2))]);
    let forces = [-100_000., 1_000., 1_000., 0., 0., 600e6];
    let report = |model: &Model, method, ambiguous| {
        let amplification = if ambiguous {
            [1.5, 2.].map(|factor| sepika_design_jp::RcShearAmplification {
                factor: Some(factor),
                ..Default::default()
            })
        } else {
            Default::default()
        };
        station_report_with_amplification(
            model,
            method,
            Some(forces[0]),
            forces,
            &[0., 0.5, 1.],
            amplification,
        )
    };
    let warned = |result: &sepika_design_jp::MemberDesignCheckReport, grade: &str, label: &str| {
        result
            .diagnostics
            .iter()
            .any(|d| d.code == "D07048" && d.message.contains(grade) && d.message.contains(label))
    };
    for (method, ambiguous) in [
        (QdMethod::Qd1, false),
        (QdMethod::Min, false),
        (QdMethod::Min, true),
    ] {
        let result = report(&model, method, ambiguous);
        let rows = &result.member_checks;
        assert!(rows.iter().any(|(_, _, row)| matches!(row, CheckOutcome::Skipped { reason }
            if ["QD1", "j端", "柱頭", "USD685B", "降伏強度 Fy"].iter().all(|text| reason.contains(*text))
            && reason.contains("割増に必要な地震方向") == ambiguous)), "{rows:?}");
        assert!(rows.iter().any(|(_, pos, row)| *pos == 1. &&
            matches!(row, CheckOutcome::Checked(r) if r.components.iter().any(|c| c.kind == CheckKind::AxialBending && c.ratio > 1.))), "{rows:?}");
        assert!(!rows.iter().any(|(_, _, row)| matches!(row, CheckOutcome::Checked(r) if r.components.iter().any(|c| c.kind == CheckKind::Shear))));
        assert!(result
            .rc_section_references
            .iter()
            .all(|(_, _, r)| r.components.iter().all(|c| c.kind != CheckKind::Shear)));
        for grade in ["USD685A", "USD685B"] {
            assert!(
                warned(&result, grade, "短期用基準強度"),
                "{:?}",
                result.diagnostics
            );
            assert!(!warned(&result, grade, "QD1"), "{:?}", result.diagnostics);
        }
    }
    model.materials[3].fy = Some(685.);
    let restored = report(&model, QdMethod::Qd1, false);
    assert_near(midspan_qd1(&restored).0, 206_101.275_220, 1e-6);
    for grade in ["USD685A", "USD685B"] {
        assert!(
            warned(&restored, grade, "QD1"),
            "{:?}",
            restored.diagnostics
        );
    }
}

#[test]
fn missing_short_term_allowable_does_not_suppress_independent_qd2_overload() {
    let mut model = column::column_model(false, 0.0);
    model.elements[COLUMN.index()].rigid_zone.face_i = Some(0.0);
    let mut material = model.materials[REBAR.index()].clone();
    material.id = fixture::WRONG_REBAR;
    material.name = "USD685B".into();
    material.fy = Some(685.0);
    model.sections[0].rebar_material = Some(material.id);
    model.materials.push(material);
    let forces = [-100_000., 300_000., 0., 0., 0., 0.];
    for method in [QdMethod::Qd2, QdMethod::Min] {
        let rows = check(&model, method, Some(forces[0]), forces);
        let shear = shear_component(&rows).unwrap_or_else(|| panic!("{rows:?}"));
        assert_near(
            shear.ratio,
            450_000. / reference::COLUMN_ALLOWABLE_SHEAR_N,
            1e-12,
        );
        if method == QdMethod::Min {
            assert!(shear.detail.contains("QD2へ切替"), "{shear:?}");
        }
        assert!(rows.iter().any(
            |row| matches!(row,CheckOutcome::Skipped{reason} if reason.contains("短期用基準強度"))
        ));
    }

    let material = &mut model.materials[fixture::WRONG_REBAR.index()];
    material.fy = None;
    material.approved_rebar.short_term_n_mm2 = Some(685.);
    let minimum = check(&model, QdMethod::Min, Some(forces[0]), forces);
    assert!(shear_component(&minimum).is_none(), "{minimum:?}");
    assert!(minimum.iter().any(|row| matches!(row, CheckOutcome::Skipped { reason }
        if reason.contains("内法高さ") && reason.contains("降伏強度 Fy") && !reason.contains("QD2へ切替"))), "{minimum:?}");
    let qd2 = check(&model, QdMethod::Qd2, Some(forces[0]), forces);
    assert_near(
        shear_component(&qd2).unwrap().ratio,
        450_000. / reference::COLUMN_ALLOWABLE_SHEAR_N,
        1e-12,
    );
    assert!(!qd2.iter().any(
        |row| matches!(row, CheckOutcome::Skipped { reason } if reason.contains("降伏強度 Fy"))
    ));
}
