use super::*;
use sepika_core::model::PostLateralSupport;
#[cfg(feature = "gui")]
use sepika_core::model::SecondaryMemberKind;
mod fixture {
    include!(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../sepika-core/tests/support/steel_secondary_post_model.rs"
    ));
}
fn calculated() -> App {
    let mut app = App::default();
    let mut model = fixture::steel_post_model();
    let dead = model.post_design_inputs[0].lateral_loads[0].case;
    model.combinations[0].terms = vec![(dead, f64::MAX), (dead, 1.0), (dead, -f64::MAX)];
    app.load_model(model);
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    app.run_design_check();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let post = app
        .current_design_results()
        .expect("直接間柱検定")
        .beam_checks[0]
        .2
        .post
        .as_ref()
        .unwrap();
    assert!(!post.complete(), "{post:?}");
    assert!(post.combinations[0]
        .reasons
        .iter()
        .any(|r| r.contains("せん断力の断面形状・方向")));
    app
}

#[test]
fn invalid_floor_support_keeps_independent_post_design_and_reports_unchecked_beam() {
    use sepika_core::{ids::*, model::*};
    let mut model = fixture::steel_post_model();
    model.load_cases[0].kind = LoadCaseKind::Other;
    let mut floor = sepika_core::section_shape::SectionShape::RcSlab { thickness: 150.0 }
        .to_section(SectionId(3), "S150".into());
    floor.frame_use = Some(FrameSectionUse::Slab);
    floor.material = Some(MaterialId(0));
    model.sections.push(floor);
    let mut beam = model.sections[1].clone();
    beam.id = SectionId(4);
    beam.name = "J1".into();
    beam.frame_use = Some(FrameSectionUse::Beam);
    model.sections.push(beam);
    model.unassigned_beams.push(SecondaryMember {
        id: SecondaryMemberId(1),
        ends: SecondaryMemberEnds::Detached([[0.0, 1000.0, 0.0], [1000.0, 1000.0, 0.0]]),
        section: Some(SectionId(4)),
        ..Default::default()
    });
    model.slabs.push(Slab {
        id: SlabId(0),
        shape: SlabShape::Attached {
            anchor: RegionAnchor::Line {
                nodes: [NodeId(0), NodeId(1)],
                span: [0.0, 1.0],
                transfer: LoadTransfer::Anchor,
            },
            extent: [1000.0; 2],
        },
        plate: SlabPlate {
            section: Some(SectionId(3)),
            loads: vec![AreaLoad {
                kind: "手入力".into(),
                value: 0.005,
            }],
            ..Default::default()
        },
        reference_story: None,
        vertical_eccentricity_mm: None,
        tip_loads: Vec::new(),
    });
    let mut app = App::default();
    assert!(app.load_model(model));
    app.run_design_check();
    let baseline = app.current_design_results().unwrap();
    assert_eq!(baseline.slab_checks.len(), 1);
    let post = baseline.beam_checks[0].2.post.clone().unwrap();
    assert!(post.combinations[0].lateral_reactions.is_some());
    app.core.model.elements[0].section = Some(SectionId(2));
    app.core.scoped.staleness.mark_edited();
    assert!(app.current_design_results().is_none());
    let slabs = app.core.model.slabs.clone();
    app.run_design_check();
    let results = app.current_design_results().unwrap();
    assert!(results.slab_checks.is_empty());
    let current_post = &results.beam_checks[0].2.post.as_ref().unwrap().combinations[0];
    assert_eq!(
        current_post.lateral_reactions,
        post.combinations[0].lateral_reactions
    );
    assert_eq!(current_post.displacement, post.combinations[0].displacement);
    assert_eq!(
        current_post.gravity_reactions,
        post.combinations[0].gravity_reactions
    );
    assert_eq!(results.beam_checks.len(), 2);
    assert!(results.beam_checks[1].2.unchecked);
    let error = app.core.scoped.last_error.as_deref().unwrap();
    assert!(
        error.contains("Slab 0") && error.contains("大梁用途"),
        "{error}"
    );
    assert_eq!(app.core.model.slabs, slabs);

    app.core.model.elements[0].section = Some(SectionId(1));
    let first = app.core.model.nodes.len() as u32;
    for (i, x) in [0., 1000.].into_iter().enumerate() {
        let mut node = app.core.model.nodes[0].clone();
        node.id = NodeId(first + i as u32);
        node.coord = [x, 5000., 0.];
        app.core.model.nodes.push(node);
    }
    let SlabShape::Attached {
        anchor: RegionAnchor::Line { nodes, .. },
        ..
    } = &mut app.core.model.slabs[0].shape
    else {
        unreachable!()
    };
    *nodes = [NodeId(first), NodeId(first + 1)];
    let before = app.core.model.clone();
    app.core.scoped.staleness.mark_edited();
    app.run_design_check();
    let results = app.current_design_results().unwrap();
    assert!(results.slab_checks.is_empty());
    assert_eq!(results.beam_checks[0].2.post.as_ref(), Some(&post));
    let error = app.core.scoped.last_error.as_deref().unwrap();
    assert!(
        error.contains("Slab 0") && error.contains("荷重支持先が欠落"),
        "{error}"
    );
    assert!(app.core.model.eq_ignoring_dofmap(&before));

    let model = &mut app.core.model;
    model.slabs = slabs;
    model.unassigned_beams.extend([
        SecondaryMember {
            id: SecondaryMemberId(2),
            ends: SecondaryMemberEnds::Detached([[-1000., 1500., 0.], [1000., 1500., 0.]]),
            ..Default::default()
        },
        SecondaryMember {
            id: SecondaryMemberId(3),
            section: Some(SectionId(4)),
            ends: SecondaryMemberEnds::Supported(
                [
                    SupportMemberId::Primary(ElemId(0)),
                    SupportMemberId::Secondary(SecondaryMemberId(2)),
                ]
                .map(|support| SecondaryMemberAnchor {
                    support,
                    position: 0.5,
                }),
            ),
            ..Default::default()
        },
    ]);
    model.next_secondary_member_id = 4;
    app.core.scoped.staleness.mark_edited();
    let before = app.core.model.clone();
    app.run_design_check();
    let results = app
        .current_design_results()
        .unwrap_or_else(|| panic!("{:?}", app.core.scoped.last_error));
    assert_eq!(results.slab_checks.len(), 1);
    assert_eq!(results.beam_checks[0].2.post.as_ref(), Some(&post));
    let error = app.core.scoped.last_error.as_deref().unwrap();
    assert!(
        error.contains("二次部材 3") && error.contains("SecondaryMemberId(2)"),
        "{error}"
    );
    assert!(app.core.model.eq_ignoring_dofmap(&before));
}

#[test]
fn floor_load_checks_the_selected_small_beam_before_the_nominal_boundary() {
    use sepika_core::{ids::*, model::*};
    let mut model = fixture::steel_post_model();
    model.panel_zone = PanelZoneMode::None;
    model.load_cases[0].kind = LoadCaseKind::Other;
    let mut beam = model.sections[1].clone();
    beam.id = SectionId(3);
    beam.name = "J".into();
    beam.frame_use = Some(FrameSectionUse::Beam);
    model.sections.push(beam);
    let mut slab = sepika_core::section_shape::SectionShape::RcSlab { thickness: 150. }
        .to_section(SectionId(4), "S150".into());
    slab.frame_use = Some(FrameSectionUse::Slab);
    slab.material = Some(MaterialId(0));
    model.sections.push(slab);
    for (i, [x, y]) in [
        [0., 5000.],
        [4000., 5000.],
        [4000., 8000.],
        [0., 8000.],
        [-500., 4000.],
        [-500., 6000.],
        [4500., 4000.],
        [4500., 6000.],
    ]
    .into_iter()
    .enumerate()
    {
        model.nodes.push(Node {
            id: NodeId(4 + i as u32),
            coord: [x, y, 0.],
            ..model.nodes[0].clone()
        });
    }
    for (i, [a, b]) in [[4, 5], [5, 6], [6, 7], [7, 4], [8, 9], [10, 11]]
        .into_iter()
        .enumerate()
    {
        model.elements.push(ElementData {
            id: ElemId(4 + i as u32),
            nodes: [NodeId(a), NodeId(b)].into_iter().collect(),
            ..model.elements[0].clone()
        });
    }
    let slab_id = model.add_enclosed_slab_from_nodes(
        &[NodeId(4), NodeId(5), NodeId(6), NodeId(7)],
        SlabPlate {
            section: Some(SectionId(4)),
            method: DistributionMethod::OneWay,
            one_way: Some(OneWayDir::Y),
            loads: vec![AreaLoad {
                kind: "DL".into(),
                value: 0.005,
            }],
            ..Default::default()
        },
    );
    let key = SecondaryMemberId(1);
    model.unassigned_beams.push(SecondaryMember {
        id: key,
        section: Some(SectionId(3)),
        ends: SecondaryMemberEnds::Supported([ElemId(8), ElemId(9)].map(|elem| {
            SecondaryMemberAnchor {
                support: SupportMemberId::Primary(elem),
                position: 0.5,
            }
        })),
        ..Default::default()
    });
    model.next_secondary_member_id = 2;
    model.elements[4].section = None;
    let mut app = App::default();
    assert!(app.load_model(model));
    for section in [None, Some(SectionId(2))] {
        let model = &mut app.core.model;
        model.elements[4].section = section;
        let slab = model.slab(slab_id).unwrap();
        assert!(sepika_load::floor::distribute_slab_w(model, slab, 0.005).is_ok());
        assert!(sepika_load::floor::distribute_slab_resolved(model, slab, 0.005).is_ok());
        let transfer = sepika_load::cascade::solve(model, |_| 0.005, false).unwrap();
        assert!(transfer.members[&key].distribution_ready);
        assert_eq!(transfer.members[&key].reactions, [15000.; 2]);
        let (nodal, primary) = transfer.primary_loads(model);
        assert!(nodal.is_empty());
        assert_eq!(
            primary.iter().map(|load| load.elem).collect::<Vec<_>>(),
            [ElemId(8), ElemId(9)]
        );
        assert_eq!(transfer.leftover_region_loads.len(), 1);
        assert_eq!(transfer.leftover_region_loads[0].elem, ElemId(6));

        let before = model.clone();
        app.core.scoped.staleness.mark_edited();
        app.run_design_check();
        let results = app
            .current_design_results()
            .unwrap_or_else(|| panic!("{:?}", app.core.scoped.last_error));
        assert_eq!(
            results.slab_checks.len(),
            1,
            "{:?}",
            app.core.scoped.last_error
        );
        assert_eq!(app.core.model.slabs, before.slabs);
        assert_eq!(
            app.core.model.floor_assignment_regions,
            before.floor_assignment_regions
        );
        assert_eq!(app.core.model.unassigned_beams, before.unassigned_beams);
        assert_eq!(app.core.model.elements[4].section, section);
    }
    app.core.model.elements[6].section = None;
    let local = sepika_load::cascade::solve_for_design(&app.core.model, |_| 0.005, false).unwrap();
    assert!(local
        .member_support_error(key)
        .unwrap()
        .contains("支持部材 6"));
    assert!(local.leftover_region_loads.is_empty());
    app.core.model.elements[6].section = Some(SectionId(1));
    app.core.model.unassigned_beams.clear();
    let model = &app.core.model;
    let slab = model.slab(slab_id).unwrap();
    for error in [
        sepika_load::floor::distribute_slab_w(model, slab, 0.005).unwrap_err(),
        sepika_load::floor::distribute_slab_resolved(model, slab, 0.005).unwrap_err(),
        sepika_load::cascade::solve(model, |_| 0.005, false).unwrap_err(),
    ] {
        assert!(matches!(
            error,
            sepika_load::floor::FloorDistributionError::Support(reason)
                if reason.contains("支持部材 4") && reason.contains("大梁用途")
        ));
    }
}

#[test]
fn invalid_enclosed_wall_support_does_not_suppress_post_lateral_results() {
    use sepika_core::{ids::*, model::*};
    let mut model = fixture::steel_post_model();
    model.panel_zone = PanelZoneMode::None;
    let mut concrete = model.materials[0].clone();
    concrete.id = MaterialId(1);
    concrete.name = "Fc24".into();
    concrete.category = MaterialCategory::Concrete;
    concrete.fc = Some(24.);
    concrete.fy = None;
    concrete.density = 2.4e-9;
    model.materials.push(concrete);
    let mut wall = sepika_core::section_shape::SectionShape::RcWall {
        thickness: 150.,
        ps: 0.0025,
        pwh_ratio: None,
        pwv_ratio: None,
    }
    .to_section(SectionId(3), "W".into());
    wall.frame_use = Some(FrameSectionUse::Wall);
    wall.material = Some(MaterialId(1));
    model.sections.push(wall);
    model.add_enclosed_wall_plate_from_nodes(
        &[NodeId(0), NodeId(1), NodeId(3), NodeId(2)],
        WallPlate {
            id: WallPlateId(0),
            shape: WallPlateShape::Enclosed,
            section: Some(SectionId(3)),
            dl_support: Some(WallDlSupport::LowerBeam),
            self_weight_shares: Vec::new(),
            opening_area: 0.,
            opening_weight: 0.,
            openings: Vec::new(),
            loads: Vec::new(),
            slit: Default::default(),
            src_steel_plate: None,
            src_wall_detailing_confirmed: false,
        },
    );
    let mut floor = sepika_core::section_shape::SectionShape::RcSlab { thickness: 150. }
        .to_section(SectionId(4), "S150".into());
    floor.frame_use = Some(FrameSectionUse::Slab);
    floor.material = Some(MaterialId(1));
    model.sections.push(floor);
    model.slabs.push(Slab {
        id: SlabId(0),
        shape: SlabShape::Attached {
            anchor: RegionAnchor::Line {
                nodes: [NodeId(2), NodeId(3)],
                span: [0., 1.],
                transfer: LoadTransfer::Anchor,
            },
            extent: [1000.; 2],
        },
        plate: SlabPlate {
            section: Some(SectionId(4)),
            ..Default::default()
        },
        reference_story: None,
        vertical_eccentricity_mm: None,
        tip_loads: Vec::new(),
    });
    let mut app = App::default();
    assert!(app.load_model(model));
    app.run_design_check();
    let baseline = app
        .current_design_results()
        .unwrap_or_else(|| panic!("{:?}", app.core.scoped.last_error))
        .beam_checks[0]
        .2
        .post
        .clone()
        .unwrap();
    assert!(baseline.combinations[0].gravity_reactions.is_some());
    assert!(baseline.combinations[0].lateral_reactions.is_some());
    assert_eq!(app.current_design_results().unwrap().slab_checks.len(), 1);
    app.core.model.elements[0].section = Some(SectionId(2));
    app.core.scoped.staleness.mark_edited();
    let before = app.core.model.clone();
    app.run_design_check();
    let post = app.current_design_results().unwrap().beam_checks[0]
        .2
        .post
        .as_ref()
        .unwrap();
    assert_eq!(
        post.combinations[0].lateral_reactions,
        baseline.combinations[0].lateral_reactions
    );
    assert_eq!(
        post.combinations[0].displacement,
        baseline.combinations[0].displacement
    );
    assert_eq!(
        post.combinations[0].gravity_reactions,
        baseline.combinations[0].gravity_reactions
    );
    assert!(app
        .core
        .scoped
        .last_error
        .as_deref()
        .unwrap()
        .contains("壁版 0"));
    assert!(before.eq_ignoring_dofmap(&app.core.model));

    app.core.model.elements[0].section = Some(SectionId(1));
    let mut column = app.core.model.sections[2].clone();
    column.id = SectionId(5);
    column.name = "未割当材料の柱".into();
    column.material = None;
    app.core.model.sections.push(column);
    for (section, reference) in [(None, "断面"), (Some(SectionId(5)), "材料")] {
        app.core.model.elements[2].section = section;
        app.core.scoped.staleness.mark_edited();
        let before = app.core.model.clone();
        app.run_design_check();
        let results = app
            .current_design_results()
            .unwrap_or_else(|| panic!("{:?}", app.core.scoped.last_error));
        assert_eq!(results.slab_checks.len(), 1);
        assert_eq!(results.beam_checks[0].2.post.as_ref(), Some(&baseline));
        let error = app.core.scoped.last_error.as_deref().unwrap();
        assert!(
            error.contains("壁版 0") && error.contains(&format!("周辺支持材の{reference}")),
            "{error}"
        );
        assert_eq!(app.core.model.slabs, before.slabs);
        assert_eq!(app.core.model.wall_plates, before.wall_plates);
        assert_eq!(
            app.core.model.wall_assignment_regions,
            before.wall_assignment_regions
        );
        assert_eq!(app.core.model.elements[2].section, section);
    }
}

fn calculate_post_with_deflection_ratio_overflow(app: &mut App) {
    let model = &mut app.core.model;
    model.combinations[0].name = "たわみ限界超過の組合せ".into();
    model.materials[0].young = 205_000.0;
    let input = &mut model.post_design_inputs[0];
    input.lateral_support = PostLateralSupport::Pinned;
    input.deflection_limit_denom = Some(f64::MAX);
    input.lateral_loads[0].direction = [1.0, 0.0];
    input.lateral_loads[0].load = sepika_core::model::MemberLoadKind::Distributed {
        a: 0.0,
        b: 3000.0,
        w1: 2e5,
        w2: 2e5,
    };
    app.core.scoped.staleness.mark_edited();
    app.run_design_check();
}

#[test]
fn post_deflection_overflow_failure_roundtrips_without_a_numeric_ratio() {
    let mut app = calculated();
    calculate_post_with_deflection_ratio_overflow(&mut app);
    let version = sepika_core::result_contract::DESIGN_CONTRACT_VERSION;
    let (loaded, path) = super::result_contract_tests::restore(
        &app,
        None,
        Some(version),
        "1577-deflection-overflow",
    );
    let checks = &loaded.current_design_results().unwrap().beam_checks;
    assert_eq!(*checks, app.current_design_results().unwrap().beam_checks);
    let c = &checks[0].2.post.as_ref().unwrap().combinations[0];
    assert!(c.deflection_limit_exceeded_without_ratio);
    assert!(c.deflection_ratio.is_none());
    assert!(checks[0].2.deflection_span_ratio.is_finite());
    std::fs::remove_file(path).unwrap();
}

#[test]
fn post_inputs_results_roundtrip_and_design_edit_invalidates() {
    let app = calculated();
    let version = sepika_core::result_contract::DESIGN_CONTRACT_VERSION;
    let (mut loaded, path) =
        super::result_contract_tests::restore(&app, None, Some(version), "1097-post");
    assert_eq!(
        loaded.core.model.post_design_inputs,
        app.core.model.post_design_inputs
    );
    assert_eq!(
        loaded.current_design_results().unwrap().beam_checks,
        app.current_design_results().unwrap().beam_checks
    );
    let mut changed = loaded.core.model.post_design_inputs[0].clone();
    changed.lateral_support = PostLateralSupport::FixedStart;
    assert!(loaded.core.scoped.undo.run(
        &mut loaded.core.model,
        Box::new(sepika_edit::SetPostDesignInput {
            member: changed.member,
            input: Some(changed)
        })
    ));
    loaded.core.scoped.staleness.mark_edited();
    assert!(loaded.current_design_results().is_none());
    loaded.run_design_check();
    assert!(!loaded.current_design_results().unwrap().beam_checks[0]
        .2
        .post
        .as_ref()
        .unwrap()
        .complete());
    let (old, old_path) =
        super::result_contract_tests::restore(&app, None, Some(version - 1), "1097-old");
    assert!(old.current_design_results().is_none());

    let normal_load = loaded.core.model.post_design_inputs[0].lateral_loads[0]
        .load
        .clone();
    loaded.core.model.post_design_inputs[0].lateral_loads[0].load =
        sepika_core::model::MemberLoadKind::Point {
            a: 3000.0,
            p: 1e306,
        };
    loaded.core.scoped.staleness.mark_edited();
    loaded.run_design_check();
    let (partial, partial_path) =
        super::result_contract_tests::restore(&loaded, None, Some(version), "1577-partial-post");
    let saved_checks = &partial.current_design_results().unwrap().beam_checks;
    assert_eq!(
        *saved_checks,
        loaded.current_design_results().unwrap().beam_checks
    );
    let combination = &saved_checks[0].2.post.as_ref().unwrap().combinations[0];
    assert!(combination.gravity_reactions.is_some());
    assert_eq!(
        combination.lateral_reactions,
        Some([[1e306, 0.0], [0.0, 0.0]])
    );
    assert!(combination.support_moments.is_none());
    let displacement = combination.displacement.as_ref().unwrap();
    assert_eq!(displacement.axes_mm, [None, Some(0.0)]);
    assert!(displacement.resultant_mm.is_none());

    loaded.core.model.materials[0].young = 2.05e-303;
    let input = &mut loaded.core.model.post_design_inputs[0];
    input.lateral_support = PostLateralSupport::Pinned;
    input.lateral_loads[0].load = normal_load;
    input.lateral_loads[0].direction = [0.01, 0.9999_f64.sqrt()];
    loaded.core.scoped.staleness.mark_edited();
    loaded.run_design_check();
    let (partial_displacement, displacement_path) = super::result_contract_tests::restore(
        &loaded,
        None,
        Some(version),
        "1577-partial-displacement",
    );
    let saved_checks = &partial_displacement
        .current_design_results()
        .unwrap()
        .beam_checks;
    assert_eq!(
        *saved_checks,
        loaded.current_design_results().unwrap().beam_checks
    );
    let combination = &saved_checks[0].2.post.as_ref().unwrap().combinations[0];
    let displacement = combination.displacement.as_ref().unwrap();
    assert!((displacement.axes_mm[0].unwrap() / 4.462086848252602e305 - 1.0).abs() < 1e-8);
    assert!(displacement.axes_mm[1].is_none());
    assert!(displacement.resultant_mm.is_none());
    assert!(saved_checks[0].2.deflection_span_ratio.is_finite());
    std::fs::remove_file(path).unwrap();
    std::fs::remove_file(old_path).unwrap();
    std::fs::remove_file(partial_path).unwrap();
    std::fs::remove_file(displacement_path).unwrap();
}
#[cfg(feature = "gui")]
#[test]
fn production_post_input_and_design_button_pointer_events() {
    let mut app = calculated();
    let normal_load = app.core.model.post_design_inputs[0].lateral_loads[0]
        .load
        .clone();
    let ctx = egui::Context::default();
    fn draw(
        ctx: &egui::Context,
        app: &mut App,
        input: bool,
        events: Vec<egui::Event>,
    ) -> egui::FullOutput {
        ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(2600.0, 5000.0),
                )),
                events,
                ..Default::default()
            },
            |ui| {
                if input {
                    crate::tables::secondary::secondary_member_list(
                        app,
                        ui,
                        SecondaryMemberKind::Post,
                    );
                } else {
                    crate::design_view::design_table(ui, app);
                }
            },
        )
    }
    fn pos(out: &egui::FullOutput, text: &str) -> egui::Pos2 {
        for exact in [true, false] {
            if let Some(p) = out.shapes.iter().find_map(|s| match &s.shape {
                egui::Shape::Text(t)
                    if if exact {
                        t.galley.job.text == text
                    } else {
                        t.galley.job.text.contains(text)
                    } =>
                {
                    Some(t.pos + t.galley.size() / 2.0)
                }
                _ => None,
            }) {
                return p;
            }
        }
        panic!("表示なし: {text}")
    }
    fn click(ctx: &egui::Context, app: &mut App, input: bool, p: egui::Pos2) {
        for pressed in [true, false] {
            draw(
                ctx,
                app,
                input,
                vec![
                    egui::Event::PointerMoved(p),
                    egui::Event::PointerButton {
                        pos: p,
                        button: egui::PointerButton::Primary,
                        pressed,
                        modifiers: egui::Modifiers::NONE,
                    },
                ],
            );
        }
    }
    let out = draw(&ctx, &mut app, true, vec![]);
    click(&ctx, &mut app, true, pos(&out, "SM0 検定入力"));
    let out = draw(&ctx, &mut app, true, vec![]);
    click(&ctx, &mut app, true, pos(&out, "始端固定・終端自由"));
    assert_eq!(
        app.core.model.post_design_inputs[0].lateral_support,
        PostLateralSupport::FixedStart
    );
    assert!(app.current_design_results().is_none());
    draw(&ctx, &mut app, false, vec![]);
    let out = draw(&ctx, &mut app, false, vec![]);
    click(&ctx, &mut app, false, pos(&out, "検定を再実行"));
    assert!(
        app.current_design_results().is_some(),
        "error={:?}, validity={:?}",
        app.core.scoped.last_error,
        app.require_design_input()
    );
    let out = draw(&ctx, &mut app, false, vec![]);
    let p = pos(&out, "間柱 間柱P1");
    click(&ctx, &mut app, false, p);
    let out = draw(&ctx, &mut app, false, vec![]);
    assert!(out.shapes.iter().any(|s|matches!(&s.shape,egui::Shape::Text(t) if t.galley.job.text.contains("自動転送しません"))));

    let model = &mut app.core.model;
    let dead = model.post_design_inputs[0].lateral_loads[0].case;
    model.combinations[0].name = "係数を算定できない組合せ".into();
    model.combinations[0].terms = vec![(dead, f64::MAX); 2];
    app.core.scoped.staleness.mark_edited();
    app.run_design_check();
    let out = draw(&ctx, &mut app, false, vec![]);
    pos(&out, "係数を算定できない組合せ");
    pos(&out, "荷重組合せ係数の合計が非有限です");
    assert_eq!(
        out.shapes
            .iter()
            .filter(|s| matches!(&s.shape, egui::Shape::Text(t)
        if t.galley.job.text == "未算定"))
            .count(),
        3
    );
    assert!(!out.shapes.iter().any(|s| matches!(&s.shape, egui::Shape::Text(t)
        if t.galley.job.text.contains("鉛直端部反力") || t.galley.job.text.contains("同位置合成最大"))));

    let model = &mut app.core.model;
    model.combinations[0].name = "等厚角形鋼管の組合せ".into();
    model.combinations[0].terms = vec![(dead, 1.0)];
    model.materials[0].young = 2.05e155;
    model.post_design_inputs[0].lateral_loads[0].load =
        sepika_core::model::MemberLoadKind::Distributed {
            a: 0.0,
            b: 3000.0,
            w1: 1e155,
            w2: 1e155,
        };
    app.core.scoped.staleness.mark_edited();
    app.run_design_check();
    draw(&ctx, &mut app, false, vec![]);
    let out = draw(&ctx, &mut app, false, vec![]);
    pos(&out, "等厚角形鋼管の組合せ");
    pos(&out, "鉛直端部反力");
    pos(&out, "同位置合成最大");

    let model = &mut app.core.model;
    model.combinations[0].name = "横荷重応答を算定できない組合せ".into();
    model.post_design_inputs[0].lateral_loads[0].load =
        sepika_core::model::MemberLoadKind::Distributed {
            a: 0.0,
            b: 3000.0,
            w1: 1e305,
            w2: 1e305,
        };
    app.core.scoped.staleness.mark_edited();
    app.run_design_check();
    draw(&ctx, &mut app, false, vec![]);
    let out = draw(&ctx, &mut app, false, vec![]);
    pos(&out, "横荷重応答を算定できない組合せ");
    pos(&out, "鉛直端部反力 始 1.070 / 終 0.000 kN");
    assert!(!out
        .shapes
        .iter()
        .any(|s| matches!(&s.shape, egui::Shape::Text(t)
        if t.galley.job.text.contains("横反力 X"))));
    pos(&out, "同位置合成最大 未算定");

    let model = &mut app.core.model;
    model.combinations[0].name = "固定端曲げを算定できない組合せ".into();
    model.post_design_inputs[0].lateral_loads[0].load = sepika_core::model::MemberLoadKind::Point {
        a: 3000.0,
        p: 1e306,
    };
    app.core.scoped.staleness.mark_edited();
    app.run_design_check();
    draw(&ctx, &mut app, false, vec![]);
    let out = draw(&ctx, &mut app, false, vec![]);
    pos(&out, "固定端曲げを算定できない組合せ");
    pos(&out, "固定端曲げの計算で非有限値が発生しました");
    pos(&out, "横反力 X");
    pos(&out, "固定端曲げ 未算定");

    let model = &mut app.core.model;
    model.combinations[0].name = "弱軸方向の変位を算定できない組合せ".into();
    model.materials[0].young = 2.05e-303;
    let input = &mut model.post_design_inputs[0];
    input.lateral_support = PostLateralSupport::Pinned;
    input.lateral_loads[0].load = normal_load;
    input.lateral_loads[0].direction = [0.01, 0.9999_f64.sqrt()];
    app.core.scoped.staleness.mark_edited();
    app.run_design_check();
    draw(&ctx, &mut app, false, vec![]);
    let out = draw(&ctx, &mut app, false, vec![]);
    pos(&out, "強軸方向 4.4621e305 mm");
    pos(&out, "弱軸方向 未算定");
    pos(&out, "同位置合成最大 未算定");

    calculate_post_with_deflection_ratio_overflow(&mut app);
    draw(&ctx, &mut app, false, vec![]);
    let out = draw(&ctx, &mut app, false, vec![]);
    pos(&out, "たわみ限界超過の組合せ");
    pos(&out, "たわみ検定比の乗算で非有限値が発生しました");
    pos(&out, "たわみ検定比 NG（限界超過、比は未算定）");
}

#[cfg(feature = "gui")]
#[test]
fn section_editor_shows_missing_corner_radius_before_commit() {
    let mut app = App::default();
    app.ui.scoped.section_draft.kind = crate::section_editor::ShapeKind::SteelBox;
    let ctx = egui::Context::default();
    let before = app.core.model.clone();
    let revision = app.core.scoped.undo.revision();
    let out = ctx.run_ui(
        egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                egui::vec2(2600.0, 4000.0),
            )),
            ..Default::default()
        },
        |ui| crate::section_editor::section_editor_panel(ui, &mut app),
    );
    assert!(out.shapes.iter().any(
        |s| matches!(&s.shape,egui::Shape::Text(t) if t.galley.job.text.contains("角部外半径"))
    ));
    assert!(app.core.model.eq_ignoring_dofmap(&before));
    assert_eq!(app.core.scoped.undo.revision(), revision);
}
