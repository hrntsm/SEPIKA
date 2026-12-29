pub(super) fn explicit_story_inputs(fls: &[f64]) -> Vec<sepika_core::model::Story> {
    fls.iter()
        .enumerate()
        .map(|(i, &fl)| {
            sepika_core::model::Story::new(
                StoryId(i as u32),
                format!("{}F", i + 1),
                Some(fl),
                Some(0.0),
            )
        })
        .collect()
}

/// 剛域自動算定・危険断面フィルタのテスト用モデル。
/// `sample::portal_frame`（対角材を含む変則的な接続）と異なり、
/// 柱(node0-node1)・梁(node1-node2)・柱(node2-node3)が各節点で厳密に直交する
/// 素直なポータルフレーム（柱 H-300x300x10x15・梁 H-400x200x8x13、SN400B）。
/// - node0(柱1脚部)・node3(柱2脚部): 他要素と接続しない → face=0（節点芯のまま）
/// - node1(柱1頭部/梁始端)・node2(梁終端/柱2頭部): 柱・梁が直交 → face>0
fn aligned_portal_frame() -> sepika_core::model::Model {
    use sepika_core::model::{
        ElementData, ElementKind, EndCondition, ForceRegime, LoadCase, LocalAxis, Material,
        MemberLoad, MemberLoadKind, Node,
    };
    use sepika_core::section_shape::SectionShape;

    let mut model = sepika_core::model::Model {
        stories: [0.0, 3000.0]
            .into_iter()
            .enumerate()
            .map(|(i, fl)| {
                sepika_core::model::Story::new(
                    StoryId(i as u32),
                    format!("{}F", i + 1),
                    Some(fl),
                    Some(0.0),
                )
            })
            .collect(),
        ..Default::default()
    };

    let coords = [
        [0.0, 0.0, 0.0],
        [0.0, 0.0, 3000.0],
        [4000.0, 0.0, 3000.0],
        [4000.0, 0.0, 0.0],
    ];
    for (i, c) in coords.iter().enumerate() {
        model.nodes.push(Node {
            id: NodeId(i as u32),
            coord: *c,
            restraint: if i == 0 || i == 3 {
                sepika_core::dof::Dof6Mask::FIXED
            } else {
                sepika_core::dof::Dof6Mask::FREE
            },
            mass: None,
            story: None,
            support_spring: None,
        });
    }

    // S造では剛域長がゼロになり、剛域の自動算定を検証できない。
    let column_rebar = sepika_core::section_shape::RcRectColumnRebar {
        main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
        x: vec![4],
        y: vec![4],
        cover: 40.0,
        hoop: sepika_core::section_shape::RectColumnHoop {
            dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
            pitch: 100.0,
            legs_x: 2,
            legs_y: 2,
        },
    };
    let beam_rebar = sepika_core::section_shape::RcBeamRebar {
        main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
        top: vec![2],
        bottom: vec![2],
        cover: 40.0,
        stirrup: sepika_core::section_shape::BeamStirrup {
            dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
            pitch: 100.0,
            legs: 2,
        },
    };
    let col_shape = SectionShape::RcColumnRect {
        b: 300.0,
        d: 300.0,
        rebar: column_rebar,
    };
    let beam_shape = SectionShape::RcBeamRect {
        b: 200.0,
        d: 400.0,
        rebar: beam_rebar,
    };
    model.sections.push({
        let mut section = col_shape.to_section(SectionId(0), "柱 RC-300x300".into());
        section.frame_use = Some(sepika_core::model::FrameSectionUse::Column);
        section
    });
    model.sections.push({
        let mut section = beam_shape.to_section(SectionId(1), "梁 RC-200x400".into());
        section.frame_use = Some(sepika_core::model::FrameSectionUse::Girder);
        section
    });

    model.materials.push(Material {
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
        id: sepika_core::ids::MaterialId(0),
        name: "FC24".into(),
        category: MaterialCategory::Concrete,
        young: 23000.0,
        poisson: 0.2,
        density: 2.4e-9,
        shear: None,
        fc: Some(24.0),
        fy: None,
    });
    model.materials.push(Material {
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
        id: sepika_core::ids::MaterialId(1),
        name: "SD345".into(),
        category: MaterialCategory::Rebar,
        young: 205000.0,
        poisson: 0.3,
        density: 7.85e-9,
        shear: None,
        fc: None,
        fy: Some(345.0),
    });
    for sec in &mut model.sections {
        sec.material = Some(sepika_core::ids::MaterialId(0));
        sec.rebar_material = Some(sepika_core::ids::MaterialId(1));
        sec.shear_rebar_material = Some(sepika_core::ids::MaterialId(1));
    }

    let members = [
        (0u32, 0u32, 1u32, 0u32, [1.0, 0.0, 0.0]),
        (1, 1, 2, 1, [0.0, 0.0, 1.0]),
        (2, 2, 3, 0, [1.0, 0.0, 0.0]),
    ];
    for (id, i, j, sec, ref_vector) in members {
        model.elements.push(ElementData {
            id: ElemId(id),
            kind: ElementKind::Beam,
            nodes: [NodeId(i), NodeId(j)].into_iter().collect(),
            section: Some(SectionId(sec)),
            local_axis: LocalAxis { ref_vector },
            end_cond: [EndCondition::Fixed, EndCondition::Fixed],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        });
    }

    model.load_cases.push(LoadCase {
        origin: Default::default(),
        kind: Default::default(),
        id: LoadCaseId(0),
        name: "長期".into(),
        nodal: Vec::new(),
        member: vec![MemberLoad::manual(
            ElemId(1),
            [0.0, 0.0, -1.0],
            MemberLoadKind::Distributed {
                a: 0.0,
                b: 4000.0,
                w1: 10.0,
                w2: 10.0,
            },
        )],
    });

    model
}

/// `poll_job` が完了するまで待つ（タイムアウト5秒でパニック、10ms 間隔でポーリング）。
pub(super) fn wait_for_job(app: &mut App) {
    let start = std::time::Instant::now();
    while !app.poll_job() {
        assert!(
            start.elapsed() < std::time::Duration::from_secs(5),
            "ジョブが時間内に完了しませんでした"
        );
        std::thread::sleep(std::time::Duration::from_millis(10));
    }
}

/// 正方形スラブ（4000×4000）+ 外周4本の梁を持つモデル
/// （`make_slab_test_model` の正方形版。正方形は `TriTrapezoid` で全辺
/// 三角形分布になるためスラブ→荷重ケース同期の検算がしやすい）。
pub(super) fn make_square_slab_test_model() -> sepika_core::model::Model {
    use sepika_core::ids::FloorRegionId;
    use sepika_core::model::{
        AreaLoad, DistributionMethod, ElementData, ElementKind, EndCondition, ForceRegime,
        LocalAxis, Node,
    };

    let mk_node = |id: u32, x: f64, y: f64| Node {
        id: NodeId(id),
        coord: [x, y, 0.0],
        restraint: Default::default(),
        mass: None,
        story: None,
        support_spring: None,
    };
    let nodes = vec![
        mk_node(0, 0.0, 0.0),
        mk_node(1, 4000.0, 0.0),
        mk_node(2, 4000.0, 4000.0),
        mk_node(3, 0.0, 4000.0),
    ];
    let mk_beam = |id: u32, i: u32, j: u32| ElementData {
        id: ElemId(id),
        kind: ElementKind::Beam,
        nodes: [NodeId(i), NodeId(j)].into_iter().collect(),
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
    let elements = vec![
        mk_beam(0, 0, 1),
        mk_beam(1, 1, 2),
        mk_beam(2, 2, 3),
        mk_beam(3, 3, 0),
    ];
    let mut model = sepika_core::model::Model {
        nodes,
        elements,
        ..Default::default()
    };
    let slab_id = model.add_enclosed_slab_from_nodes(
        &[NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
        SlabPlate {
            datum: Default::default(),
            fixed_reinforcement: None,
            top_reinforcement: None,
            section: None,
            loads: vec![AreaLoad {
                kind: "DL".into(),
                value: 0.005,
            }],
            usage: None,
            method: DistributionMethod::TriTrapezoid,
            one_way: None,
        },
    );
    let mut region = FloorRegion::new(
        FloorRegionId(0),
        vec![NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
    );
    region.slab_ids.push(slab_id);
    // 小梁の分配による検定には床領域の境界節点を覆う剛床が必要になる。
    let diaphragm = sepika_core::model::Constraint::RigidDiaphragm {
        story: sepika_core::ids::StoryId(0),
        master: NodeId(0),
        slaves: vec![NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
        weight: None,
        ci_override: None,
    };
    model.stories.push(
        serde_json::from_value(serde_json::json!({
            "id": 0, "name": "1F", "elevation": 0.0, "sl_offset_mm": 0.0,
            "node_ids": [0, 1, 2, 3], "seismic_weight": null
        }))
        .unwrap(),
    );
    model.floor_regions.push(region);
    model.constraints.push(diaphragm);
    init_test_slab_placements(&mut model);
    model.validate_reference_ids().expect("床モデルの参照整合");
    model
}

fn assign_massless_slab_sections(model: &mut sepika_core::model::Model) {
    init_test_slab_placements(model);
    use sepika_core::ids::{MaterialId, SectionId};
    use sepika_core::model::Material;
    let material = MaterialId(model.materials.len() as u32);
    model.materials.push(Material {
        id: material,
        name: "分配検証用の無質量鋼材".into(),
        category: sepika_core::model::MaterialCategory::Steel,
        young: 205000.0,
        poisson: 0.3,
        density: 0.0,
        shear: None,
        fc: None,
        fy: Some(235.0),
        concrete_class: Default::default(),
        approved_rebar: Default::default(),
        strength_factor: None,
    });
    let section = SectionId(model.sections.len() as u32);
    let mut plate = sepika_core::section_shape::SectionShape::RcSlab { thickness: 100.0 }
        .to_section(section, "分配検証用の無質量床板".into());
    plate.frame_use = Some(sepika_core::model::FrameSectionUse::Slab);
    plate.material = Some(material);
    model.sections.push(plate);
    for slab in &mut model.slabs {
        let section = slab.plate.section.get_or_insert(section);
        if model.sections[section.index()].material.is_none() {
            model.sections[section.index()].material = Some(material);
        }
    }
}

pub(super) fn set_floor_test_self_weight_geometry(model: &mut sepika_core::model::Model) {
    init_test_slab_placements(model);
    use sepika_core::ids::{MaterialId, SectionId};
    use sepika_core::model::{FrameSectionUse, Material, MaterialCategory};
    use sepika_core::section_shape::SectionShape;
    let material = MaterialId(model.materials.len() as u32);
    model.materials.push(Material {
        id: material,
        name: "SS400".into(),
        category: MaterialCategory::Steel,
        young: 205000.0,
        poisson: 0.3,
        density: 0.0,
        shear: None,
        fc: None,
        fy: Some(235.0),
        concrete_class: Default::default(),
        approved_rebar: Default::default(),
        strength_factor: None,
    });
    for section in &mut model.sections {
        if section.frame_use == Some(FrameSectionUse::Beam) {
            model
                .secondary_beam_bolts
                .insert(section.name.clone(), super::beam_bolt_tests::connection(2));
        }
        if section.depth > 0.0 && section.width > 0.0 && section.shape.is_none() {
            section.shape = Some(SectionShape::SteelH {
                height: section.depth,
                width: section.width,
                web_thick: 8.0_f64.min(section.width / 4.0),
                flange_thick: 13.0_f64.min(section.depth / 4.0),
                root_r: Some(0.0),
            });
        }
        if section.material.is_none() {
            section.material = Some(material);
        }
    }
    let id = SectionId(model.sections.len() as u32);
    let mut section = SectionShape::SteelH {
        height: 400.0,
        width: 200.0,
        web_thick: 8.0,
        flange_thick: 13.0,
        root_r: Some(0.0),
    }
    .to_section(id, "床分配検証用支持梁".into());
    section.frame_use = Some(FrameSectionUse::Girder);
    section.material = Some(material);
    model.sections.push(section);
    for element in &mut model.elements {
        if element.section.is_none() {
            element.section = Some(id);
        }
    }
    assign_massless_slab_sections(model);
}

pub(super) fn make_floor_secondary_beam_test_model() -> sepika_core::model::Model {
    use sepika_core::ids::SectionId;
    use sepika_core::model::{SecondaryMember, SecondaryMemberKind, Section, SlabUsage};

    let mut model = make_square_slab_test_model();
    model.slabs[0].plate.usage = Some(SlabUsage::Office);
    model.sections.push(Section {
        frame_use: Some(sepika_core::model::FrameSectionUse::Beam),
        id: SectionId(0),
        name: "H-400".into(),
        area: 10000.0,
        iy: 1.0e8,
        iz: 1.0e7,
        j: 1.0e6,
        depth: 400.0,
        width: 200.0,
        as_y: 0.0,
        as_z: 0.0,
        floor: None,
        panel_thickness: None,
        thickness: None,
        shape: None,
        material: None,
        rebar_material: None,
        shear_rebar_material: None,
        property_basis: Default::default(),
    });
    let mk_mid = |id: u32, x: f64, y: f64| sepika_core::model::Node {
        id: NodeId(id),
        coord: [x, y, 0.0],
        restraint: Default::default(),
        mass: None,
        story: None,
        support_spring: None,
    };
    model.nodes.push(mk_mid(4, 2000.0, 0.0));
    model.nodes.push(mk_mid(5, 2000.0, 4000.0));
    let plate = model.slabs[0].plate.clone();
    model.slabs.clear();
    model.floor_assignment_regions = Default::default();
    model.floor_regions[0]
        .secondary_beams
        .push(SecondaryMember {
            display_local_axis: None,
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            gravity_end_shares: None,
            post_distances: None,
            lateral_bracing_exclusions: None,
            id: sepika_core::ids::SecondaryMemberId(0),
            kind: SecondaryMemberKind::Beam,
            ends: sepika_core::model::SecondaryMemberEnds::Supported([
                sepika_core::model::SecondaryMemberAnchor {
                    support: sepika_core::model::SupportMemberId::Primary(ElemId(0)),
                    position: 0.5,
                },
                sepika_core::model::SecondaryMemberAnchor {
                    support: sepika_core::model::SupportMemberId::Primary(ElemId(2)),
                    position: 0.5,
                },
            ]),
            section: Some(SectionId(0)),
            name: "J1".into(),
        });
    model.rebuild_floor_assignment_regions();
    let first = model
        .assign_enclosed_slab_to_matching_region(
            &[NodeId(0), NodeId(4), NodeId(5), NodeId(3)],
            plate.clone(),
        )
        .expect("左半分");
    let second = model
        .assign_enclosed_slab_to_matching_region(
            &[NodeId(4), NodeId(1), NodeId(2), NodeId(5)],
            plate,
        )
        .expect("右半分");
    model.floor_regions[0].slab_ids = vec![first, second];
    set_floor_test_self_weight_geometry(&mut model);
    model.validate().expect("validate");
    model
}

fn seismic_app_without_stories() -> App {
    use sepika_core::model::{LoadCase, LoadCaseKind};
    let mut model = crate::sample::portal_frame();
    model.stories.clear();
    model.load_cases.push(LoadCase {
        origin: Default::default(),
        id: LoadCaseId(2),
        name: EX_CASE_NAME.into(),
        kind: LoadCaseKind::Seismic,
        nodal: Vec::new(),
        member: Vec::new(),
    });
    let mut app = App::default();
    app.load_model(model);
    app
}

pub(super) fn dummy_pushover(qu: f64) -> sepika_solver::nonlinear::pushover::PushoverResult {
    sepika_solver::nonlinear::pushover::PushoverResult {
        target: None,
        wall_capacities: Vec::new(),
        rc_wall_shear_method: sepika_core::model::RcWallShearMethod::default(),
        steps: vec![],
        wall_history: None,
        wall_run: None,
        confirmed_history: None,
        ds_evaluation: None,
        capacity_evaluation: None,
        capacity_curve: vec![],
        hinges: vec![],
        shear_yields: vec![],
        shear_diagnostics: vec![],
        steel_design_issue: None,
        steel_limit_checks: vec![],
        mechanism: sepika_solver::nonlinear::pushover::MechanismType::Partial,
        qu,
        member_response: vec![],
        member_history: vec![],
        fiber_states: vec![],
        termination: Default::default(),
        rc_wall_shear: None,
    }
}

pub(super) fn dummy_lumped(
    period: f64,
    with_response: bool,
) -> sepika_solver::dynamic::lumped_mass::LumpedMassResult {
    sepika_solver::dynamic::lumped_mass::LumpedMassResult {
        model: sepika_solver::dynamic::lumped_mass::LumpedMassModel::from_stories(
            sepika_solver::dynamic::lumped_mass::LumpedMassType::EquivalentShear,
            vec![],
        ),
        modal: sepika_solver::dynamic::lumped_mass::LumpedMassModal {
            bending_rotations: Vec::new(),
            period: vec![period],
            ..Default::default()
        },
        response: with_response.then(sepika_solver::dynamic::lumped_mass::StickResponse::default),
    }
}

pub(super) fn dummy_th(time: Vec<f64>) -> sepika_solver::dynamic::timehistory::ResponseResult {
    sepika_solver::dynamic::timehistory::ResponseResult {
        wall_capacities: Vec::new(),
        rc_wall_shear_method: sepika_core::model::RcWallShearMethod::default(),
        time,
        peak_disp: vec![],
        story_drift_angle: vec![],
        history: Default::default(),
        recording: None,
        nonlinear: false,
        applied_long_term: false,
        non_converged_steps: 0,
    }
}

pub(super) fn select_holding_points(app: &mut App) {
    use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose;
    let dir = app.core.scoped.pushover_view_dir;
    let Some(bundle) = &mut app.session_mut().core.scoped.results else {
        return;
    };
    for po in [&mut bundle.pushover_x, &mut bundle.pushover_y]
        .into_iter()
        .flatten()
    {
        let Some(step) = po.capacity_curve.last().map(|p| p.step) else {
            continue;
        };
        if let Ok(mut ds) = po.evaluation_point(
            EvaluationPurpose::Ds,
            dir,
            step,
            "テストの明示採用点".into(),
        ) {
            let mut ids: std::collections::BTreeSet<_> =
                po.member_response.iter().map(|r| r.elem).collect();
            if let Some(walls) = &po.wall_history {
                ids.extend(walls.iter().map(|r| r.elem));
            }
            ds.member_capacities_n = ids.into_iter().map(|id| (id, 1_000_000.0)).collect();
            po.ds_evaluation = Some(ds);
            if po.termination
                == sepika_solver::nonlinear::pushover::PushoverTermination::TargetReached
            {
                continue;
            }
            po.capacity_evaluation = po
                .evaluation_point(
                    EvaluationPurpose::HoldingCapacity,
                    dir,
                    step,
                    "テストの明示採用点".into(),
                )
                .ok();
        }
    }
}

fn fes_718_ready_app() -> App {
    let mut app = App::default();
    app.load_model(with_explicit_pushover_gravity(crate::sample::portal_frame()));
    app.generate_stories_action();
    app.run_seismic(SeismicDir::X);
    app.run_seismic(SeismicDir::Y);
    assert!(app.core.scoped.last_error.is_none());
    app.session_mut().core.analysis_cfg.push_steps = 10;
    app.run_pushover();
    select_holding_points(&mut app);
    assert!(app.core.scoped.last_error.is_none());
    app
}

fn fl_sl_acceptance_model() -> sepika_core::model::Model {
    let mut model = crate::sample::portal_frame();
    model.stories[0].elevation = Some(3500.0);
    model.stories[0].sl_offset_mm = Some(-500.0);
    model.stories[1].elevation = Some(7000.0);
    model.stories[1].sl_offset_mm = Some(-600.0);
    for node in &mut model.nodes {
        node.coord[2] = if node.coord[2] == 0.0 { 3000.0 } else { 6400.0 };
    }
    model
}

fn init_test_slab_placements(model: &mut sepika_core::model::Model) {
    use sepika_core::{ids::StoryId, model::Story};
    if model.stories.is_empty() {
        model
            .stories
            .push(Story::new(StoryId(0), "基準階".into(), Some(0.), Some(0.)));
    }
    if model.stories.len() == 1 {
        let fl = model.stories[0].fl_mm().unwrap() + 3500.;
        model
            .stories
            .push(Story::new(StoryId(1), "上階".into(), Some(fl), Some(0.)));
    }
    let reference = model.stories[0].id;
    let fl = model.stories[0].fl_mm().unwrap();
    let levels: Vec<_> = model
        .slabs
        .iter()
        .map(|slab| {
            slab.boundary_coords(model)
                .and_then(|p| p.first().map(|p| p[2]))
                .unwrap_or(fl)
        })
        .collect();
    for (slab, z) in model.slabs.iter_mut().zip(levels) {
        if slab.reference_story.is_none() {
            slab.reference_story = Some(reference);
            slab.vertical_eccentricity_mm = Some(z - fl);
        }
    }
}

pub(super) fn assign_zero_density_test_frame_sections(model: &mut sepika_core::model::Model) {
    if !model
        .elements
        .iter()
        .any(|e| e.kind.is_primary_frame_support() && e.section.is_none())
    {
        return;
    }
    let seed = crate::sample::portal_frame();
    let material_id = MaterialId(model.materials.len() as u32);
    let mut material = seed.materials[0].clone();
    material.id = material_id;
    material.density = 0.0;
    model.materials.push(material);
    let column = SectionId(model.sections.len() as u32);
    let girder = SectionId(column.0 + 1);
    for (id, template) in [(column, 0), (girder, 1)] {
        let mut section = seed.sections[template].clone();
        section.id = id;
        section.material = Some(material_id);
        model.sections.push(section);
    }
    for element in &mut model.elements {
        if element.kind.is_primary_frame_support() && element.section.is_none() {
            let a = model.nodes[element.nodes[0].index()].coord;
            let b = model.nodes[element.nodes[1].index()].coord;
            element.section = Some(if (b[2] - a[2]).abs() > (b[0] - a[0]).hypot(b[1] - a[1]) {
                column
            } else {
                girder
            });
        }
    }
}
