fn explicit_stories(levels: &[f64]) -> Vec<Story> {
    levels
        .iter()
        .enumerate()
        .map(|(i, &fl)| {
            Story::new(
                StoryId(i as u32),
                sepika_core::model::default_story_name(i),
                Some(fl),
                Some(0.0),
            )
        })
        .collect()
}

use super::geom::dist3;
use super::*;
use sepika_core::dof::Dof6Mask;
use sepika_core::ids::{ElemId, FloorRegionId, MaterialId, SectionId, WallPlateId, WallRegionId};
use sepika_core::model::MemberLoadKind;
use sepika_core::model::{
    DamperSpec, ElementData, EndCondition, FloorRegion, ForceRegime, FrameSectionUse, LoadCase,
    LoadCaseKind, LoadCfg, LocalAxis, Material, MaterialCategory, MemberLoad, NodalLoad, Node,
    RigidZone, SecondaryMember, SecondaryMemberKind, Section, WallPlate, WallRegion,
};
use sepika_core::section_shape::SectionShape;

/// 2 層 × 1 スパンの平面ラーメン（各レベル 2 節点）。
fn two_story_model() -> Model {
    let mut model = Model {
        stories: explicit_stories(&[0.0, 3500.0, 7000.0]),
        ..Default::default()
    };
    let coords = [
        [0.0, 0.0, 0.0],
        [6000.0, 0.0, 0.0],
        [0.0, 0.0, 3500.0],
        [6000.0, 0.0, 3500.0],
        [0.0, 0.0, 7000.0],
        [6000.0, 0.0, 7000.0],
    ];
    for (i, c) in coords.iter().enumerate() {
        model.nodes.push(Node {
            id: NodeId(i as u32),
            coord: *c,
            restraint: if i < 2 {
                Dof6Mask::FIXED
            } else {
                Dof6Mask::FREE
            },
            mass: None,
            story: None,
            support_spring: None,
        });
    }
    model.sections.push(Section {
        frame_use: Some(FrameSectionUse::Column),
        id: SectionId(0),
        name: "S".into(),
        area: 10000.0,
        iy: 1.0e8,
        iz: 1.0e8,
        j: 1.0e8,
        depth: 300.0,
        width: 300.0,
        as_y: 8000.0,
        as_z: 8000.0,
        floor: None,
        panel_thickness: None,
        thickness: None,
        shape: None,
        material: Some(MaterialId(0)),
        rebar_material: None,
        shear_rebar_material: None,
        property_basis: Default::default(),
    });
    model.materials.push(Material {
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
        id: MaterialId(0),
        name: "SN400B".into(),
        category: MaterialCategory::Steel,
        young: 205000.0,
        poisson: 0.3,
        density: 7.85e-9,
        shear: None,
        fc: None,
        fy: None,
    });
    let conn: [(u32, u32); 6] = [(0, 2), (1, 3), (2, 4), (3, 5), (2, 3), (4, 5)];
    model.sections.push(Section {
        id: SectionId(1),
        name: "G".into(),
        frame_use: Some(FrameSectionUse::Girder),
        ..model.sections[0].clone()
    });
    for (i, (a, b)) in conn.iter().enumerate() {
        model.elements.push(ElementData {
            id: ElemId(i as u32),
            kind: ElementKind::Beam,
            nodes: [NodeId(*a), NodeId(*b)].into_iter().collect(),
            section: Some(SectionId(u32::from(i >= 4))),
            local_axis: LocalAxis {
                ref_vector: if i < 4 {
                    [1.0, 0.0, 0.0]
                } else {
                    [0.0, 0.0, 1.0]
                },
            },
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
        name: "DL".into(),
        nodal: vec![NodalLoad::manual(
            NodeId(4),
            [0.0, 0.0, -50000.0, 0.0, 0.0, 0.0],
        )],
        member: vec![MemberLoad::manual(
            ElemId(4),
            [0.0, 0.0, -1.0],
            MemberLoadKind::Distributed {
                a: 0.0,
                b: 6000.0,
                w1: 10.0,
                w2: 10.0,
            },
        )],
    });
    model
}

/// 生成結果の剛床拘束から、階 `story` のスレーブ節点を取り出す。
/// 剛床は階ではなく `Constraint::RigidDiaphragm` が保持する。
fn gen_slaves(gen: &StoryGenResult, story: StoryId) -> Vec<NodeId> {
    gen.constraints
        .iter()
        .find_map(|c| match c {
            Constraint::RigidDiaphragm {
                story: s, slaves, ..
            } if *s == story => Some(slaves.clone()),
            _ => None,
        })
        .unwrap_or_default()
}

#[test]
fn 剛床解除で壁の帰属や架構との接続が不明なら停止する() {
    use sepika_core::model::{FloorGroup, StoryPlan};
    let plan = StoryPlan {
        story: StoryId(1),
        levels: vec![],
        groups: Some(vec![FloorGroup {
            nodes: vec![NodeId(2)],
            weight_n: None,
        }]),
    };
    let mut wall = wall_model();
    wall.story_plans.push(plan.clone());
    let error = generate_stories_multi(&wall, &[]).unwrap_err();
    assert!(error.contains("壁重量"), "{error}");

    let mut m = two_story_model();
    m.story_plans.push(plan);
    let mut n = m.nodes[3].clone();
    n.id = NodeId(6);
    n.coord[0] = 9000.;
    m.nodes.push(n);
    m.load_cases[0]
        .nodal
        .push(NodalLoad::manual(NodeId(6), [0., 0., -20000., 0., 0., 0.]));
    for groups in [m.story_plans[0].groups.clone(), Some(vec![])] {
        m.story_plans[0].groups = groups;
        let error = generate_stories_multi(&m, &[LoadCaseId(0)]).unwrap_err();
        assert!(error.contains("N6") && error.contains("接続"), "{error}");
    }
}

#[test]
fn 剛床なしは手入力総量だけで均等分配しない() {
    let mut m = two_story_model();
    m.stories[1].weight_override = Some(100000.);
    m.story_plans.push(sepika_core::model::StoryPlan {
        story: StoryId(1),
        levels: vec![],
        groups: Some(vec![]),
    });
    let error = generate_stories_with_opts(&m, &[], false, MassMethod::LumpedOnly).unwrap_err();
    assert!(error.contains("内訳"), "{error}");
}

#[test]
fn 剛床の分割で所属節点ごとに重量を集計し指定値の過不足と二重所属を拒む() {
    use sepika_core::model::{FloorGroup, MassMethod, StoryPlan};
    let mut m = two_story_model();
    m.load_cases[0]
        .nodal
        .push(NodalLoad::manual(NodeId(2), [0., 0., -10000., 0., 0., 0.]));
    m.story_plans.push(StoryPlan {
        story: StoryId(1),
        levels: vec![],
        groups: Some(vec![
            FloorGroup {
                nodes: vec![NodeId(2)],
                weight_n: None,
            },
            FloorGroup {
                nodes: vec![NodeId(3)],
                weight_n: None,
            },
        ]),
    });
    let generate =
        |m: &Model| generate_stories_with_opts(m, &[LoadCaseId(0)], false, MassMethod::LumpedOnly);
    let weights = |s: &StoryGenResult| {
        s.constraints
            .iter()
            .filter_map(|c| match c {
                Constraint::RigidDiaphragm {
                    story: StoryId(1),
                    weight,
                    ..
                } => *weight,
                _ => None,
            })
            .collect::<Vec<_>>()
    };
    let auto = generate(&m).unwrap();
    assert_eq!(auto.stories[1].node_ids, [NodeId(2), NodeId(3)]);
    assert_eq!(weights(&auto), [40000., 30000.]);
    m.stories[1].weight_override = Some(80000.);
    assert!(generate(&m).unwrap_err().contains("剛床重量合計"));
    m.story_plans[0].groups.as_mut().unwrap()[0].weight_n = Some(50000.);
    let manual = generate(&m).unwrap();
    assert_eq!(weights(&manual), [50000., 30000.]);
    assert_eq!(manual.rep_nodes, auto.rep_nodes);
    m.story_plans[0].groups.as_mut().unwrap()[0]
        .nodes
        .push(NodeId(3));
    assert!(generate(&m).unwrap_err().contains("重複"));
}

#[test]
fn test_regeneration_preserves_default_and_renamed_story_names() {
    let model = two_story_model();
    assert_eq!(model.stories.len(), 3);
    let gen = generate_stories(&model, Some(LoadCaseId(0))).unwrap();
    let names: Vec<&str> = gen.stories.iter().map(|s| s.name.as_str()).collect();
    assert_eq!(names, vec!["1F", "2F", "3F"]);

    let mut named = model.clone();
    named.stories = gen.stories.clone();
    named.stories[1].name = "2FL".into();
    let regen = generate_stories(&named, Some(LoadCaseId(0))).unwrap();
    let names: Vec<&str> = regen.stories.iter().map(|s| s.name.as_str()).collect();
    assert_eq!(names, vec!["1F", "2FL", "3F"]);
}

#[test]
fn test_two_story_frame_includes_base_and_both_floor_levels() {
    let model = two_story_model();
    let gen = generate_stories(&model, Some(LoadCaseId(0))).unwrap();
    assert_eq!(gen.stories.len(), 3, "基部の床を含めて 3 階");
    assert_eq!(gen.stories[0].elevation, Some(0.0), "先頭は基部の床");
    assert_eq!(gen.stories[1].elevation, Some(3500.0));
    assert_eq!(gen.stories[2].elevation, Some(7000.0));
    assert_eq!(gen.stories[1].node_ids.len(), 2);
    assert_eq!(gen_slaves(&gen, StoryId(0)).len(), 2, "基部の床の剛床");
    assert_eq!(gen_slaves(&gen, StoryId(1)).len(), 2);
    assert_eq!(gen_slaves(&gen, StoryId(2)).len(), 2);
    assert_eq!(gen.constraints.len(), 3);
    assert_eq!(gen.node_story[0], Some(StoryId(0)));
    assert_eq!(gen.node_story[2], Some(StoryId(1)));
    assert_eq!(gen.node_story[4], Some(StoryId(2)));
    // 重量: 1F = 梁分布荷重 10 N/mm × 6000 = 60 kN + 自重、2F = 節点荷重 50 kN + 自重
    let w1 = gen.stories[1].seismic_weight.unwrap();
    let w2 = gen.stories[2].seismic_weight.unwrap();
    assert!(w1 > 60000.0, "w1={}", w1);
    assert!(w2 > 50000.0, "w2={}", w2);

    assert_eq!(gen.rep_nodes.len(), 3);
    assert_eq!(gen.generated_masters, vec![NodeId(6), NodeId(7), NodeId(8)]);
    // 固定柱脚から基部の剛床には水平剛性が伝わらず、並進を自由にすると特異になる。
    // 面内回転も剛性を持たず、慣性だけが残ると偽の低次モードが生じる。
    let base_rep = &gen.rep_nodes[0];
    assert!(base_rep.restraint.is_fixed(sepika_core::dof::Dof::Ux));
    assert!(base_rep.restraint.is_fixed(sepika_core::dof::Dof::Uy));
    assert!(base_rep.restraint.is_fixed(sepika_core::dof::Dof::Rz));

    for rep in &gen.rep_nodes[1..] {
        let mass = rep
            .mass
            .expect("CorrectedLumped: 荷重ケース分の質点質量が設定される");
        assert_eq!(mass[0], mass[1], "並進質量 Ux=Uy");
        assert_eq!(mass[2], 0.0);
        assert_eq!(mass[3], 0.0);
        assert_eq!(mass[4], 0.0);
        assert!(mass[0] > 0.0, "mass[0]={}", mass[0]);
        assert!(rep.restraint.is_fixed(sepika_core::dof::Dof::Uz));
        assert!(rep.restraint.is_fixed(sepika_core::dof::Dof::Rx));
        assert!(rep.restraint.is_fixed(sepika_core::dof::Dof::Ry));
        assert!(!rep.restraint.is_fixed(sepika_core::dof::Dof::Ux));
        assert!(!rep.restraint.is_fixed(sepika_core::dof::Dof::Uy));
        assert!(!rep.restraint.is_fixed(sepika_core::dof::Dof::Rz));
    }
    assert_eq!(gen.rep_nodes[0].story, Some(StoryId(0)));
    assert_eq!(gen.rep_nodes[1].story, Some(StoryId(1)));
    assert_eq!(gen.rep_nodes[2].story, Some(StoryId(2)));
    assert!((gen.rep_nodes[1].coord[0] - 3000.0).abs() < 1e-6);
    // 手計算(設計単位体積重量 78.5e-6 N/mm³): nw4=53728.75, nw5=3728.75,
    // gx = nw5*6000/(nw4+nw5) = 389.3747552538833
    assert!(
        (gen.rep_nodes[2].coord[0] - 389.3747552538833).abs() < 1e-6,
        "{}",
        gen.rep_nodes[2].coord[0]
    );
    assert_eq!(gen.rep_nodes[0].coord[2], 0.0);
    assert_eq!(gen.rep_nodes[1].coord[2], 3500.0);
    assert_eq!(gen.rep_nodes[2].coord[2], 7000.0);
}

#[test]
fn test_base_master_ignores_non_structural_slaves() {
    let mut model = two_story_model();
    model.sections.push(Section {
        id: SectionId(2),
        name: "J".into(),
        frame_use: Some(FrameSectionUse::Beam),
        ..model.sections[0].clone()
    });
    let free_id = NodeId(model.nodes.len() as u32);
    model.nodes.push(Node {
        id: free_id,
        coord: [3000.0, 0.0, 0.0],
        restraint: Dof6Mask::FREE,
        mass: None,
        story: None,
        support_spring: None,
    });
    let ends = sepika_core::model::SecondaryMemberEnds::Detached([
        model.nodes[0].coord,
        model.nodes[free_id.index()].coord,
    ]);
    model.unassigned_beams.push(SecondaryMember {
        display_local_axis: None,
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        gravity_end_shares: None,
        post_distances: None,
        lateral_bracing_exclusions: None,
        id: sepika_core::ids::SecondaryMemberId(0),
        kind: SecondaryMemberKind::Beam,
        ends,
        section: Some(SectionId(2)),
        name: "B1".into(),
    });

    let mut base_beam = model.elements[4].clone();
    base_beam.id = ElemId(model.elements.len() as u32);
    base_beam.nodes = [NodeId(0), NodeId(1)].into_iter().collect();
    model.elements.push(base_beam);
    let gen = generate_stories(&model, Some(LoadCaseId(0))).unwrap();
    assert!(
        gen_slaves(&gen, StoryId(0)).contains(&free_id),
        "床面にある以上スレーブには入る"
    );
    let base_rep = &gen.rep_nodes[0];
    assert!(base_rep.restraint.is_fixed(sepika_core::dof::Dof::Ux));
    assert!(base_rep.restraint.is_fixed(sepika_core::dof::Dof::Uy));
    assert!(base_rep.restraint.is_fixed(sepika_core::dof::Dof::Rz));
}

#[test]
fn test_base_master_stays_free_when_supported_by_springs() {
    let mut model = two_story_model();
    let mut vertical_only = Dof6Mask::FREE;
    vertical_only.set_fixed(sepika_core::dof::Dof::Uz);
    for n in model.nodes.iter_mut().take(2) {
        n.restraint = vertical_only;
        n.support_spring = Some([1.0e5, 1.0e5, 0.0, 0.0, 0.0, 0.0]);
    }

    let gen = generate_stories(&model, Some(LoadCaseId(0))).unwrap();
    let base_rep = &gen.rep_nodes[0];
    assert!(!base_rep.restraint.is_fixed(sepika_core::dof::Dof::Ux));
    assert!(!base_rep.restraint.is_fixed(sepika_core::dof::Dof::Uy));
    assert!(
        !base_rep.restraint.is_fixed(sepika_core::dof::Dof::Rz),
        "並進が動ける階では面内回転も剛床が担う"
    );
}

#[test]
fn test_generate_single_level_is_error() {
    let mut model = Model::default();
    model.nodes.push(Node {
        id: NodeId(0),
        coord: [0.0, 0.0, 0.0],
        restraint: Dof6Mask::FIXED,
        mass: None,
        story: None,
        support_spring: None,
    });
    assert!(generate_stories(&model, None).is_err());
}

/// 重量が非対称な 1 層モデル（自重なし・節点荷重のみで重みを制御）。
fn asymmetric_weight_model() -> Model {
    let mut model = Model {
        stories: explicit_stories(&[0.0, 3000.0]),
        ..Default::default()
    };
    let coords = [
        [0.0, 0.0, 0.0],
        [4000.0, 0.0, 0.0],
        [0.0, 0.0, 3000.0],
        [4000.0, 0.0, 3000.0],
    ];
    for (i, c) in coords.iter().enumerate() {
        model.nodes.push(Node {
            id: NodeId(i as u32),
            coord: *c,
            restraint: if i < 2 {
                Dof6Mask::FIXED
            } else {
                Dof6Mask::FREE
            },
            mass: None,
            story: None,
            support_spring: None,
        });
    }
    model.load_cases.push(LoadCase {
        origin: Default::default(),
        kind: Default::default(),
        id: LoadCaseId(0),
        name: "DL".into(),
        nodal: vec![
            NodalLoad::manual(NodeId(2), [0.0, 0.0, -100000.0, 0.0, 0.0, 0.0]),
            NodalLoad::manual(NodeId(3), [0.0, 0.0, -300000.0, 0.0, 0.0, 0.0]),
        ],
        member: vec![],
    });
    model
}

#[test]
fn test_generate_weighted_centroid_matches_hand_calc() {
    let model = asymmetric_weight_model();
    let gen = generate_stories(&model, Some(LoadCaseId(0))).unwrap();
    assert_eq!(gen.stories.len(), 2);
    let story = &gen.stories[1];
    assert_eq!(story.seismic_weight, Some(400000.0));
    assert_eq!(
        gen_slaves(&gen, StoryId(1)).len(),
        2,
        "床面上の既存節点は全てスレーブ"
    );

    assert_eq!(gen.rep_nodes.len(), 2);
    let rep = &gen.rep_nodes[1];
    assert!((rep.coord[0] - 3000.0).abs() < 1e-6, "Gx={}", rep.coord[0]);
    assert!((rep.coord[1] - 0.0).abs() < 1e-6, "Gy={}", rep.coord[1]);
    assert_eq!(rep.coord[2], 3000.0);
    // mt = ΣiW/g = 400000/g、j = Σ(iW/g)·r² = (100000*3000² + 300000*1000²)/g
    let mass = rep
        .mass
        .expect("CorrectedLumped: 自重がないため全量が質点質量になる");
    let expected_mt = 400000.0 / GRAVITY_MM_S2;
    assert!(
        (mass[0] - expected_mt).abs() < 1e-9 * expected_mt,
        "mt={}",
        mass[0]
    );
    assert_eq!(mass[0], mass[1]);
    assert_eq!(mass[2], 0.0);
    assert_eq!(mass[3], 0.0);
    assert_eq!(mass[4], 0.0);
    let expected_j =
        (100000.0 * 3000.0_f64.powi(2) + 300000.0 * 1000.0_f64.powi(2)) / GRAVITY_MM_S2;
    assert!(
        (mass[5] - expected_j).abs() < 1e-9 * expected_j,
        "j={}",
        mass[5]
    );
    assert_eq!(rep.story, Some(StoryId(1)));
    assert!(rep.restraint.is_fixed(Dof::Uz));
    assert!(rep.restraint.is_fixed(Dof::Rx));
    assert!(rep.restraint.is_fixed(Dof::Ry));
    // 要素がない入力には剛床へ写る剛性がなく、自由な代表節点を期待できない。
    assert!(rep.restraint.is_fixed(Dof::Ux));
    assert!(rep.restraint.is_fixed(Dof::Uy));
    assert!(rep.restraint.is_fixed(Dof::Rz));
    assert_eq!(gen.generated_masters, vec![NodeId(4), NodeId(5)]);
}

#[test]
fn test_generate_zero_weight_falls_back_to_geometric_centroid() {
    let mut model = Model {
        stories: explicit_stories(&[0.0, 3000.0]),
        ..Default::default()
    };
    let coords = [
        [0.0, 0.0, 0.0],
        [4000.0, 0.0, 0.0],
        [0.0, 0.0, 3000.0],
        [6000.0, 0.0, 3000.0],
    ];
    for (i, c) in coords.iter().enumerate() {
        model.nodes.push(Node {
            id: NodeId(i as u32),
            coord: *c,
            restraint: if i < 2 {
                Dof6Mask::FIXED
            } else {
                Dof6Mask::FREE
            },
            mass: None,
            story: None,
            support_spring: None,
        });
    }
    let gen = generate_stories(&model, None).unwrap();
    assert_eq!(gen.stories[1].seismic_weight, Some(0.0));
    let rep = &gen.rep_nodes[1];
    assert!((rep.coord[0] - 3000.0).abs() < 1e-6, "Gx={}", rep.coord[0]);
}

/// 密度>0の柱2本（非対称断面配置ではなく非対称 DL 節点荷重）を持つ 1 層モデル。
/// マスターの質点質量算定（CorrectedLumped の控除／LumpedOnly の全量）を検証する
/// 共通土台。
fn two_columns_with_dl_model() -> Model {
    let mut model = Model {
        stories: explicit_stories(&[0.0, 3000.0]),
        ..Default::default()
    };
    let coords = [
        [0.0, 0.0, 0.0],
        [4000.0, 0.0, 0.0],
        [0.0, 0.0, 3000.0],
        [4000.0, 0.0, 3000.0],
    ];
    for (i, c) in coords.iter().enumerate() {
        model.nodes.push(Node {
            id: NodeId(i as u32),
            coord: *c,
            restraint: if i < 2 {
                Dof6Mask::FIXED
            } else {
                Dof6Mask::FREE
            },
            mass: None,
            story: None,
            support_spring: None,
        });
    }
    model.sections.push(Section {
        frame_use: Some(FrameSectionUse::Column),
        id: SectionId(0),
        name: "COL".into(),
        area: 10000.0,
        iy: 1.0e8,
        iz: 1.0e8,
        j: 1.0e8,
        depth: 300.0,
        width: 300.0,
        as_y: 8000.0,
        as_z: 8000.0,
        floor: None,
        panel_thickness: None,
        thickness: None,
        shape: None,
        material: Some(MaterialId(0)),
        rebar_material: None,
        shear_rebar_material: None,
        property_basis: Default::default(),
    });
    model.materials.push(Material {
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
        id: MaterialId(0),
        name: "S".into(),
        category: MaterialCategory::Steel,
        young: 205000.0,
        poisson: 0.3,
        density: 7.85e-9,
        shear: None,
        fc: None,
        fy: None,
    });
    for (i, (a, b)) in [(0u32, 2u32), (1, 3)].into_iter().enumerate() {
        model.elements.push(ElementData {
            id: ElemId(i as u32),
            kind: ElementKind::Beam,
            nodes: [NodeId(a), NodeId(b)].into_iter().collect(),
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
    }
    model.load_cases.push(LoadCase {
        origin: Default::default(),
        kind: Default::default(),
        id: LoadCaseId(0),
        name: "DL".into(),
        nodal: vec![
            NodalLoad::manual(NodeId(2), [0.0, 0.0, -100000.0, 0.0, 0.0, 0.0]),
            NodalLoad::manual(NodeId(3), [0.0, 0.0, -300000.0, 0.0, 0.0, 0.0]),
        ],
        member: vec![],
    });
    model
}

#[test]
fn test_master_mass_corrected_lumped_deducts_density_self_weight() {
    let model = two_columns_with_dl_model();
    let gen =
        generate_stories_with_opts(&model, &[LoadCaseId(0)], true, MassMethod::CorrectedLumped)
            .unwrap();
    assert_eq!(gen.rep_nodes.len(), 2, "基部の床の分を含む");

    let sw_design: f64 = 78.5e-6 * 10000.0 * 3000.0;
    let sw_half = sw_design / 2.0;
    let w2 = sw_half + 100000.0;
    let w3 = sw_half + 300000.0;
    let gx = (w2 * 0.0 + w3 * 4000.0) / (w2 + w3);

    let rep = &gen.rep_nodes[1];
    assert!((rep.coord[0] - gx).abs() < 1e-6, "Gx={}", rep.coord[0]);

    let mass = rep
        .mass
        .expect("CorrectedLumped: DL節点荷重分の質点質量が設定される");
    let expected_mt = 400000.0 / GRAVITY_MM_S2;
    assert!(
        (mass[0] - expected_mt).abs() < 1e-9 * expected_mt,
        "mt={} expected={}",
        mass[0],
        expected_mt
    );
    assert_eq!(mass[0], mass[1], "並進質量 Ux=Uy");
    assert_eq!(mass[2], 0.0);
    assert_eq!(mass[3], 0.0);
    assert_eq!(mass[4], 0.0);

    let expected_j =
        (100000.0 * (0.0 - gx).powi(2) + 300000.0 * (4000.0 - gx).powi(2)) / GRAVITY_MM_S2;
    assert!(
        (mass[5] - expected_j).abs() < 1e-9 * expected_j,
        "j={} expected={}",
        mass[5],
        expected_j
    );
}

/// RC 柱 1 本（基部 z=0 固定・上端 z=3000 自由）と、柱脚節点に取り付く水平 RC 梁 1 本
/// （面積 0・せい 800）を持つ 1 層モデル。柱脚梁せい相当の追加自重だけが基部節点の質点
/// 質量に残ることの検証に使う。
fn rc_base_column_with_base_beam_model() -> Model {
    let mut model = Model {
        stories: explicit_stories(&[0.0, 3000.0]),
        ..Default::default()
    };
    let coords = [[0.0, 0.0, 0.0], [4000.0, 0.0, 0.0], [0.0, 0.0, 3000.0]];
    for (i, c) in coords.iter().enumerate() {
        model.nodes.push(Node {
            id: NodeId(i as u32),
            coord: *c,
            restraint: if i < 2 {
                Dof6Mask::FIXED
            } else {
                Dof6Mask::FREE
            },
            mass: None,
            story: None,
            support_spring: None,
        });
    }
    model.sections.push(Section {
        frame_use: Some(FrameSectionUse::Column),
        id: SectionId(0),
        name: "Col".into(),
        area: 90000.0,
        iy: 1.0e8,
        iz: 1.0e8,
        j: 1.0e8,
        depth: 300.0,
        width: 300.0,
        as_y: 8000.0,
        as_z: 8000.0,
        floor: None,
        panel_thickness: None,
        thickness: None,
        shape: Some(rc_rect_shape_with_size(300.0)),
        material: Some(MaterialId(0)),
        rebar_material: None,
        shear_rebar_material: None,
        property_basis: Default::default(),
    });
    model.sections.push(Section {
        frame_use: Some(FrameSectionUse::Girder),
        id: SectionId(1),
        name: "Beam".into(),
        area: 0.0,
        iy: 1.0e8,
        iz: 1.0e8,
        j: 1.0e8,
        depth: 800.0,
        width: 300.0,
        as_y: 8000.0,
        as_z: 8000.0,
        floor: None,
        panel_thickness: None,
        thickness: None,
        shape: None,
        material: Some(MaterialId(0)),
        rebar_material: None,
        shear_rebar_material: None,
        property_basis: Default::default(),
    });
    model.materials.push(Material {
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
        id: MaterialId(0),
        name: "Fc24".into(),
        category: MaterialCategory::Concrete,
        young: 23000.0,
        poisson: 0.2,
        density: 2.4e-9,
        shear: None,
        fc: Some(24.0),
        fy: None,
    });
    model.elements.push(ElementData {
        id: ElemId(0),
        kind: ElementKind::Beam,
        nodes: [NodeId(0), NodeId(2)].into_iter().collect(),
        section: Some(SectionId(0)),
        local_axis: LocalAxis {
            ref_vector: [1.0, 0.0, 0.0],
        },
        end_cond: [EndCondition::Fixed, EndCondition::Fixed],
        force_regime: ForceRegime::default(),
        rigid_zone: RigidZone::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    });
    model.elements.push(ElementData {
        id: ElemId(1),
        kind: ElementKind::Beam,
        nodes: [NodeId(0), NodeId(1)].into_iter().collect(),
        section: Some(SectionId(1)),
        local_axis: LocalAxis {
            ref_vector: [0.0, 0.0, 1.0],
        },
        end_cond: [EndCondition::Fixed, EndCondition::Fixed],
        force_regime: ForceRegime::default(),
        rigid_zone: RigidZone::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    });
    model
}

#[test]
fn test_master_mass_corrected_lumped_keeps_base_column_extra_bottom() {
    let model = rc_base_column_with_base_beam_model();
    let gen = generate_stories_with_opts(&model, &[], true, MassMethod::CorrectedLumped).unwrap();
    assert_eq!(gen.rep_nodes.len(), 2, "基部の床の分を含む");

    let expected_mt = 24.0e-6 * 90000.0 * 800.0 / GRAVITY_MM_S2;

    let rep = &gen.rep_nodes[0];
    let mass = rep
        .mass
        .expect("柱脚梁せい相当の追加自重が基部階の質点質量に残る");
    assert!(
        (mass[0] - expected_mt).abs() < 1e-9 * expected_mt,
        "mt={} expected={}",
        mass[0],
        expected_mt
    );
    assert_eq!(mass[0], mass[1], "並進質量 Ux=Uy");
}

#[test]
fn column_base_weight_uses_registered_column_and_girder_roles() {
    let mut model = rc_base_column_with_base_beam_model();
    model.materials[0].density = 24.0e-6 / GRAVITY_MM_S2;
    model.sections[1].depth = 400.0;
    let bottom_force = |model: &Model| {
        let (nodal, _) =
            crate::self_weight::self_weight_case_content(model, &Default::default()).unwrap();
        -nodal.iter().find(|l| l.node == NodeId(0)).unwrap().values[2]
    };
    let w0 = 24.0e-6 * 90_000.0;
    assert!((bottom_force(&model) - w0 * 1700.0).abs() < 1e-8);

    model.nodes.extend([
        Node {
            id: NodeId(3),
            coord: [0.0, 4000.0, 0.0],
            ..model.nodes[1].clone()
        },
        Node {
            id: NodeId(4),
            coord: [0.0, 0.0, -3000.0],
            ..model.nodes[1].clone()
        },
    ]);
    let mut horizontal_column = model.sections[0].clone();
    horizontal_column.id = SectionId(2);
    horizontal_column.name = "水平柱".into();
    horizontal_column.depth = 1200.0;
    horizontal_column.area = 0.0;
    model.sections.push(horizontal_column);
    let mut steel = model.materials[0].clone();
    steel.id = MaterialId(1);
    steel.name = "SN400".into();
    steel.category = MaterialCategory::Steel;
    steel.density = 7.85e-9;
    steel.fc = None;
    steel.fy = Some(235.0);
    model.materials.push(steel);
    let mut vertical_girder = model.sections[1].clone();
    vertical_girder.id = SectionId(3);
    vertical_girder.name = "鉛直大梁".into();
    vertical_girder.material = Some(MaterialId(1));
    vertical_girder.shape = Some(SectionShape::SteelFlatBar {
        width: 100.0,
        thick: 100.0,
    });
    model.sections.push(vertical_girder);
    model.elements.push(ElementData {
        id: ElemId(2),
        nodes: [NodeId(0), NodeId(3)].into_iter().collect(),
        section: Some(SectionId(2)),
        ..model.elements[1].clone()
    });
    assert!((bottom_force(&model) - w0 * 1700.0).abs() < 1e-8);
    model.elements.push(ElementData {
        id: ElemId(3),
        nodes: [NodeId(0), NodeId(4)].into_iter().collect(),
        section: Some(SectionId(3)),
        ..model.elements[0].clone()
    });
    assert!((bottom_force(&model) - w0 * 1700.0).abs() < 1e-8);
    model.sections[3].frame_use = Some(FrameSectionUse::Column);
    assert!((bottom_force(&model) - w0 * 1500.0).abs() < 1e-8);
}

#[test]
fn test_master_mass_lumped_only_keeps_density_self_weight() {
    let model = two_columns_with_dl_model();
    let gen =
        generate_stories_with_opts(&model, &[LoadCaseId(0)], true, MassMethod::LumpedOnly).unwrap();
    assert_eq!(gen.rep_nodes.len(), 2, "基部の床の分を含む");

    let sw_design: f64 = 78.5e-6 * 10000.0 * 3000.0;
    let gx = (100000.0 * 0.0 + (sw_design / 2.0 + 300000.0) * 4000.0)
        / (sw_design / 2.0 + 100000.0 + sw_design / 2.0 + 300000.0);

    let sw_per_column = 7.85e-9 * 10000.0 * 3000.0 * GRAVITY_MM_S2;
    let sw_half = sw_per_column / 2.0;
    let w2 = sw_half + 100000.0;
    let w3 = sw_half + 300000.0;

    let rep = &gen.rep_nodes[1];
    let mass = rep
        .mass
        .expect("LumpedOnly: 地震用重量の全量が質点質量になる");
    let expected_mt = (w2 + w3) / GRAVITY_MM_S2;
    assert!(
        (mass[0] - expected_mt).abs() < 1e-9 * expected_mt,
        "mt={} expected={}",
        mass[0],
        expected_mt
    );
    assert_eq!(mass[0], mass[1], "並進質量 Ux=Uy");

    let expected_j = (w2 * (0.0 - gx).powi(2) + w3 * (4000.0 - gx).powi(2)) / GRAVITY_MM_S2;
    assert!(
        (mass[5] - expected_j).abs() < 1e-9 * expected_j,
        "j={} expected={}",
        mass[5],
        expected_j
    );
}

#[test]
fn test_steel_line_design_weight_and_physical_mass_are_separated() {
    let (len, area) = (4000.0, 90000.0);
    let model = single_beam_model(len, 7.85e-9, area, None, RigidZone::default(), None);

    let (corrected, lumped) = generate_and_check_mass_methods(&model);
    // 地震用重量（設計）: 78.5e-6 N/mm³ × A × L の上端半分。
    let design = 78.5e-6 * area * len / 2.0;
    assert!(
        (corrected.stories[1].seismic_weight.unwrap() - design).abs() < 1e-6,
        "設計重量が 78.5 ベースでない: {}",
        corrected.stories[1].seismic_weight.unwrap()
    );
    assert!(corrected.rep_nodes[1].mass.is_none());

    let physical = 7.85e-9 * area * len * GRAVITY_MM_S2 / 2.0;
    let m = lumped.rep_nodes[1].mass.expect("LumpedOnly は質点を持つ");
    assert!(
        (m[0] - physical / GRAVITY_MM_S2).abs() < 1e-9 * (physical / GRAVITY_MM_S2),
        "動的質量が 7.85 ベースでない: {}",
        m[0]
    );
    assert!((corrected.stories[1].seismic_weight.unwrap() / GRAVITY_MM_S2 - m[0]).abs() > 1e-6);
    let dm = lumped.stories[1].dynamic_mass.expect("階の動的質量");
    assert!(dm.mass_equiv_weight_n > 0.0);
    assert!(dm.mass_equiv_weight_n < lumped.stories[1].seismic_weight.unwrap());
    assert!((dm.mass_equiv_weight_n - physical).abs() < 1e-9 * physical);
}

#[test]
fn test_dynamic_mass_is_independent_of_mass_method() {
    let model = two_story_model();
    let corrected =
        generate_stories_with_opts(&model, &[LoadCaseId(0)], true, MassMethod::CorrectedLumped)
            .unwrap();
    let lumped =
        generate_stories_with_opts(&model, &[LoadCaseId(0)], true, MassMethod::LumpedOnly).unwrap();

    assert_eq!(corrected.stories.len(), lumped.stories.len());
    for (c, l) in corrected.stories.iter().zip(lumped.stories.iter()) {
        assert!(c.dynamic_mass.is_some(), "動的質量が未算定");
        assert_eq!(
            c.dynamic_mass, l.dynamic_mass,
            "質量方式で動的質量が変わっている: {:?} vs {:?}",
            c.dynamic_mass, l.dynamic_mass
        );
    }
}

#[test]
fn test_dynamic_mass_matches_between_density_and_synced_paths() {
    let mut model = two_story_model();
    model.load_cases.clear();
    let (nodal, member) =
        crate::self_weight::self_weight_case_content(&model, &LoadCfg::default()).unwrap();
    model.load_cases.push(LoadCase {
        origin: Default::default(),
        kind: LoadCaseKind::Dead,
        id: LoadCaseId(0),
        name: "DL".into(),
        nodal,
        member,
    });

    let by_density = generate_stories_with_opts(&model, &[], true, MassMethod::LumpedOnly).unwrap();
    let by_case =
        generate_stories_with_synced_self_weight(&model, &[LoadCaseId(0)], MassMethod::LumpedOnly)
            .unwrap();

    let mut any_positive = false;
    for (d, c) in by_density.stories.iter().zip(by_case.stories.iter()) {
        let dm = d.dynamic_mass.expect("動的質量");
        any_positive |= dm.mass_equiv_weight_n > 0.0;
        assert_eq!(
            d.dynamic_mass, c.dynamic_mass,
            "密度経路と自重同期経路で動的質量が一致しない"
        );
    }
    assert!(
        any_positive,
        "動的質量が 0 のままでは 2 経路の差を検出できない"
    );
    let mut any_positive = false;
    for (a, b) in by_density.rep_nodes.iter().zip(by_case.rep_nodes.iter()) {
        let ma = a.mass.map(|m| m[0]).unwrap_or(0.0);
        let mb = b.mass.map(|m| m[0]).unwrap_or(0.0);
        any_positive |= ma > 0.0;
        assert!(
            (ma - mb).abs() < 1e-9 * ma.max(1.0),
            "true/false 経路で動的質量が一致しない: density={ma} case={mb}"
        );
    }
    assert!(
        any_positive,
        "質点質量が 0 のままでは密度直接算入と自重ケースの差を検出できない"
    );
}

#[test]
fn test_weight_override_does_not_change_dynamic_mass() {
    let mut model = two_story_model();
    let before = generate_stories(&model, Some(LoadCaseId(0))).unwrap();
    let before_dm: Vec<_> = before.stories.iter().map(|s| s.dynamic_mass).collect();

    model.stories = before.stories.clone();
    let override_value = 1.0e9;
    model.stories[1].weight_override = Some(override_value);
    let after = generate_stories(&model, Some(LoadCaseId(0))).unwrap();

    assert_eq!(after.stories[1].seismic_weight, Some(override_value));
    assert_ne!(
        before_dm[1].map(|m| m.mass_equiv_weight_n),
        Some(override_value)
    );
    for (b, a) in before_dm.iter().zip(after.stories.iter()) {
        assert_eq!(
            *b, a.dynamic_mass,
            "weight_override が物理質量（動的質量）へ影響している"
        );
    }
}

#[test]
fn test_dynamic_mass_inertia_about_mass_center_3d() {
    let mut model = Model {
        stories: explicit_stories(&[0.0, 3000.0]),
        ..Default::default()
    };
    let coords = [
        [0.0, 0.0, 0.0],
        [4000.0, 2000.0, 0.0],
        [0.0, 0.0, 3000.0],
        [4000.0, 2000.0, 3000.0],
    ];
    for (i, c) in coords.iter().enumerate() {
        model.nodes.push(Node {
            id: NodeId(i as u32),
            coord: *c,
            restraint: if i < 2 {
                Dof6Mask::FIXED
            } else {
                Dof6Mask::FREE
            },
            mass: None,
            story: None,
            support_spring: None,
        });
    }
    let w = [100000.0, 300000.0];
    model.load_cases.push(LoadCase {
        origin: Default::default(),
        kind: LoadCaseKind::Dead,
        id: LoadCaseId(0),
        name: "DL".into(),
        nodal: vec![
            NodalLoad::manual(NodeId(2), [0.0, 0.0, -w[0], 0.0, 0.0, 0.0]),
            NodalLoad::manual(NodeId(3), [0.0, 0.0, -w[1], 0.0, 0.0, 0.0]),
        ],
        member: vec![],
    });

    let gen = generate_stories(&model, Some(LoadCaseId(0))).unwrap();
    let dm = gen.stories[1].dynamic_mass.expect("動的質量");

    let w_sum = w[0] + w[1];
    assert!(
        (dm.mass_equiv_weight_n - w_sum).abs() < 1e-6,
        "w_sum={}",
        dm.mass_equiv_weight_n
    );
    let gx = (w[0] * coords[2][0] + w[1] * coords[3][0]) / w_sum;
    let gy = (w[0] * coords[2][1] + w[1] * coords[3][1]) / w_sum;
    assert!(
        (dm.center_xy_mm[0] - gx).abs() < 1e-6,
        "gx={}",
        dm.center_xy_mm[0]
    );
    assert!(
        (dm.center_xy_mm[1] - gy).abs() < 1e-6,
        "gy={}",
        dm.center_xy_mm[1]
    );
    let expected = [
        3.0e11 / GRAVITY_MM_S2,
        1.2e12 / GRAVITY_MM_S2,
        6.0e11 / GRAVITY_MM_S2,
    ];
    for (actual, expected) in dm.horizontal_inertia_t_mm2.iter().zip(expected) {
        assert!((actual - expected).abs() < 1e-9 * expected);
    }
    assert!(
        (dm.horizontal_inertia_t_mm2[0] + dm.horizontal_inertia_t_mm2[1] - dm.inertia_t_mm2).abs()
            < 1e-9 * dm.inertia_t_mm2
    );
    // J = Σ (w/g)·((x−gx)² + (y−gy)²)。重心まわりで直接算定する。
    let j = (w[0] * ((coords[2][0] - gx).powi(2) + (coords[2][1] - gy).powi(2))
        + w[1] * ((coords[3][0] - gx).powi(2) + (coords[3][1] - gy).powi(2)))
        / GRAVITY_MM_S2;
    assert!(
        (dm.inertia_t_mm2 - j).abs() < 1e-9 * j,
        "J={} expected={}",
        dm.inertia_t_mm2,
        j
    );
}

/// `model` の主架構線材（ダンパー要素を除く）が解析の質量行列へ与える総質量相当の
/// 重量 [N]。実装（`analysis_mass_per_length`）と同じ
/// [`Model::analysis_element_mass_properties`] から求める。
fn main_frame_matrix_mass_equiv(model: &Model) -> f64 {
    let load_cfg = model.load_cfg.clone().unwrap_or_default();
    model
        .elements
        .iter()
        .filter(|e| {
            matches!(e.kind, ElementKind::Beam | ElementKind::Brace)
                && e.nodes.len() >= 2
                && !load_cfg.dampers.iter().any(|d| d.elem == e.id)
                && model.element_section(e).is_some()
                && model.element_material(e).is_some()
        })
        .map(|e| {
            model
                .analysis_element_mass_properties(e)
                .unwrap()
                .total_mass(model.member_length(e))
                * GRAVITY_MM_S2
        })
        .sum()
}

/// 両 MassMethod の公称並進総動的質量が一致することを確認する。
/// `CorrectedLumped` は「質点質量合計＋主架構の質量行列総和」、`LumpedOnly` は
/// 「質点質量合計」で総和が等しくなる。質量行列総和は実装と同じ
/// [`Model::analysis_element_mass_properties`] から求める。補正質点方式は負の差を
/// 切り上げず、負差・非有限なら生成を停止するため、生成成功時は補正質量が
/// 付加重量だけになることをこの一致が確認する。
fn generate_and_check_mass_methods(model: &Model) -> (StoryGenResult, StoryGenResult) {
    let corrected =
        generate_stories_with_opts(model, &[], true, MassMethod::CorrectedLumped).unwrap();
    let lumped = generate_stories_with_opts(model, &[], true, MassMethod::LumpedOnly).unwrap();
    let sum_mass = |gen: &StoryGenResult| {
        gen.rep_nodes
            .iter()
            .filter_map(|n| n.mass)
            .map(|m| m[0])
            .sum::<f64>()
    };
    let matrix = main_frame_matrix_mass_equiv(model) / GRAVITY_MM_S2;
    let corrected_total = sum_mass(&corrected) + matrix;
    let lumped_total = sum_mass(&lumped);
    assert!(
        (corrected_total - lumped_total).abs() < 1e-9 * lumped_total.max(1.0),
        "両方式の総動的質量が一致しない: corrected={corrected_total} lumped={lumped_total}"
    );
    (corrected, lumped)
}

/// 水平 RC 梁 1 本（スラブ厚控除が効く）と自重ゼロの RC 柱 2 本を持つ 1 層モデル。
fn rc_beam_with_slab_model() -> Model {
    let len = 6000.0;
    let mut model = Model {
        stories: explicit_stories(&[0.0, 3000.0]),
        ..Default::default()
    };
    for (i, c) in [
        [0.0, 0.0, 0.0],
        [len, 0.0, 0.0],
        [0.0, 0.0, 3000.0],
        [len, 0.0, 3000.0],
    ]
    .iter()
    .enumerate()
    {
        model.nodes.push(Node {
            id: NodeId(i as u32),
            coord: *c,
            restraint: if c[2] == 0.0 {
                Dof6Mask::FIXED
            } else {
                Dof6Mask::FREE
            },
            mass: None,
            story: None,
            support_spring: None,
        });
    }
    // 梁断面（b=400, D=700, A=280000）。スラブ厚 150 の控除で設計重量の断面積は 220000。
    model.sections.push(Section {
        frame_use: Some(FrameSectionUse::Girder),
        id: SectionId(0),
        name: "RC梁".into(),
        area: 400.0 * 700.0,
        iy: 1.0e9,
        iz: 1.0e9,
        j: 1.0e9,
        depth: 700.0,
        width: 400.0,
        as_y: 0.0,
        as_z: 0.0,
        floor: None,
        panel_thickness: None,
        thickness: None,
        shape: None,
        material: Some(MaterialId(0)),
        rebar_material: None,
        shear_rebar_material: None,
        property_basis: Default::default(),
    });
    // 自重ゼロ（A=0）の柱断面。せい 800 で水平梁のフェイス控除 400×2 を作る。
    model.sections.push(Section {
        frame_use: Some(FrameSectionUse::Column),
        id: SectionId(1),
        name: "RC柱(重量なし)".into(),
        area: 0.0,
        iy: 1.0e9,
        iz: 1.0e9,
        j: 1.0e9,
        depth: 800.0,
        width: 800.0,
        as_y: 0.0,
        as_z: 0.0,
        floor: None,
        panel_thickness: None,
        thickness: None,
        shape: Some(rc_rect_shape_with_size(800.0)),
        material: Some(MaterialId(0)),
        rebar_material: None,
        shear_rebar_material: None,
        property_basis: Default::default(),
    });
    model.materials.push(Material {
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
        id: MaterialId(0),
        name: "Fc24".into(),
        category: MaterialCategory::Concrete,
        young: 23000.0,
        poisson: 0.2,
        density: 2.4e-9,
        shear: None,
        fc: Some(24.0),
        fy: None,
    });
    for (id, a, b, sec, ref_vector) in [
        (0u32, 0u32, 2u32, 1u32, [1.0, 0.0, 0.0]),
        (1, 1, 3, 1, [1.0, 0.0, 0.0]),
        (2, 2, 3, 0, [0.0, 0.0, 1.0]),
    ] {
        model.elements.push(ElementData {
            id: ElemId(id),
            kind: ElementKind::Beam,
            nodes: [NodeId(a), NodeId(b)].into_iter().collect(),
            section: Some(SectionId(sec)),
            local_axis: LocalAxis { ref_vector },
            end_cond: [EndCondition::Fixed, EndCondition::Fixed],
            force_regime: ForceRegime::default(),
            rigid_zone: RigidZone::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        });
    }
    model.slab_thickness = 150.0;
    model.floor_regions.push(FloorRegion::new(
        FloorRegionId(0),
        vec![NodeId(2), NodeId(3)],
    ));
    model
}

#[test]
fn test_both_mass_methods_equal_for_rc_beam_with_slab_deduction() {
    generate_and_check_mass_methods(&rc_beam_with_slab_model());
}

#[test]
fn test_both_mass_methods_equal_with_secondary_member_and_damper() {
    generate_and_check_mass_methods(&secondary_beam_model());

    let damper = DamperSpec {
        elem: ElemId(0),
        total_weight: 20000.0,
    };
    let cfg = LoadCfg {
        dampers: vec![damper],
        ..Default::default()
    };
    let model = single_beam_model(
        4000.0,
        7.85e-9,
        90000.0,
        None,
        RigidZone::default(),
        Some(cfg),
    );
    generate_and_check_mass_methods(&model);
}

#[test]
fn test_line_finish_and_extra_weight_survive_corrected_lumped() {
    let (len, area) = (4000.0, 90000.0);
    let cfg = LoadCfg {
        extra_line_weight: vec![(ElemId(0), 5.0)],
        finish_area_weight: vec![(ElemId(0), 0.002)],
        ..Default::default()
    };
    let model = single_beam_model(len, 7.85e-9, area, None, RigidZone::default(), Some(cfg));
    let gen = generate_stories_with_opts(&model, &[], true, MassMethod::CorrectedLumped).unwrap();
    let top = gen.rep_nodes[1].mass.expect("付加重量が質点に残る");
    let phi = 2.0 * (300.0 + 300.0);
    let extra = (5.0 * len + 0.002 * phi * len) / 2.0;
    assert!(
        (top[0] - extra / GRAVITY_MM_S2).abs() < 1e-9 * (extra / GRAVITY_MM_S2),
        "付加重量が質点から消えた: {}",
        top[0]
    );
}

#[test]
fn 個別割増と面換算と節点集中重量は密度集計と同期済み固定荷重で一致する() {
    use sepika_core::model::{SupportMemberId, WeightAssignment, WeightScope, WeightValue};
    let mut model = single_beam_model(
        4000.,
        7.85e-9,
        90000.,
        None,
        RigidZone::default(),
        Some(LoadCfg::default()),
    );
    let host = WeightScope::Member(SupportMemberId::Primary(ElemId(0)));
    model.weight_settings.assignments = vec![
        WeightAssignment {
            scope: host.clone(),
            name: String::new(),
            value: WeightValue::SteelFactor(1.2),
        },
        WeightAssignment {
            scope: host,
            name: "設備".into(),
            value: WeightValue::Area {
                area_n_mm2: 0.0005,
                width_mm: 2400.,
            },
        },
        WeightAssignment {
            scope: WeightScope::Node(NodeId(1)),
            name: "機器".into(),
            value: WeightValue::Point { weight_n: 2500. },
        },
    ];
    let (corrected, lumped) = generate_and_check_mass_methods(&model);
    let (nodal, member) =
        crate::self_weight::self_weight_case_content(&model, model.load_cfg.as_ref().unwrap())
            .unwrap();
    model.load_cases = vec![LoadCase {
        id: LoadCaseId(0),
        name: "DL".into(),
        kind: LoadCaseKind::Dead,
        origin: Default::default(),
        nodal,
        member,
    }];
    for (method, density) in [
        (MassMethod::CorrectedLumped, corrected),
        (MassMethod::LumpedOnly, lumped),
    ] {
        let synced =
            generate_stories_with_synced_self_weight(&model, &[LoadCaseId(0)], method).unwrap();
        for g in [density, synced] {
            // 上端で躯体 16,956 N（物理質量 1.6956 t）、線重量 2,400 N、集中重量 2,500 N。
            let story = &g.stories[1];
            assert!((story.seismic_weight.unwrap() - 21856.).abs() < 1e-6);
            assert!(
                (story.dynamic_mass.unwrap().mass_equiv_weight_n
                    - (1.6956 * GRAVITY_MM_S2 + 4900.))
                    .abs()
                    < 1e-6
            );
            let expected = if method == MassMethod::CorrectedLumped {
                4900.
            } else {
                1.6956 * GRAVITY_MM_S2 + 4900.
            };
            assert!((g.rep_nodes[1].mass.unwrap()[0] * GRAVITY_MM_S2 - expected).abs() < 1e-6);
        }
    }
}

#[test]
fn test_steel_weight_factor_scales_matrix_mass_and_stays_consistent() {
    let (len, area) = (4000.0, 90000.0);
    let cfg = LoadCfg {
        steel_weight_factor: 1.3,
        ..Default::default()
    };
    let model = single_beam_model(len, 7.85e-9, area, None, RigidZone::default(), Some(cfg));
    let (gen, lumped) = generate_and_check_mass_methods(&model);
    // 割増は要素分布質量へ一度だけ掛かり、躯体分の補正質点は残らない。
    let analysis = model
        .analysis_element_mass_properties(&model.elements[0])
        .unwrap();
    let body_mass = 7.85e-9 * area * len;
    assert!(
        (analysis.mass_per_length * len - body_mass * 1.3).abs() < 1e-12,
        "要素分布質量に割増が掛かっていない: {}",
        analysis.mass_per_length * len
    );
    assert!(
        gen.rep_nodes.iter().all(|node| node.mass.is_none()),
        "躯体分の割増を補正質点へ二重計上している: {:?}",
        gen.rep_nodes
            .iter()
            .map(|node| node.mass)
            .collect::<Vec<_>>()
    );
    let m = lumped.rep_nodes[1].mass.expect("質点質量");
    let physical_half = 7.85e-9 * area * len * GRAVITY_MM_S2 * 1.3 / 2.0;
    assert!(
        (m[0] - physical_half / GRAVITY_MM_S2).abs() < 1e-9 * (physical_half / GRAVITY_MM_S2),
        "動的質量に factor が物理ベースで掛かっていない: {}",
        m[0]
    );
}

#[test]
fn rounded_partial_supplied_mass_errors_are_not_zero_filled() {
    use sepika_core::model::{PropertyBasis, SectionPropertyBasis};
    let mut model = rounded_column_model();
    model.sections[0] = steel_h_shape().to_section(SectionId(0), "正常H".into());
    model.sections[0].frame_use = Some(FrameSectionUse::Column);
    model.sections[0].material = Some(MaterialId(0));
    let mut unknown = SectionShape::SteelBox {
        height: 400.0,
        width: 200.0,
        thick: 12.0,
        horizontal_thick: 12.0,
        corner_r: None,
    }
    .input_section(SectionId(1), "角R未入力".into())
    .unwrap();
    unknown.frame_use = Some(FrameSectionUse::Column);
    unknown.material = Some(MaterialId(0));
    unknown.area = 8184.0;
    unknown.property_basis.area = PropertyBasis::Supplied;
    assert_eq!(unknown.resolved_area().unwrap(), 8184.0);
    model.sections.push(unknown);
    let mut second = model.elements[0].clone();
    second.id = ElemId(1);
    second.section = Some(SectionId(1));
    model.elements.push(second);
    for error in [
        model
            .element_mass_properties(&model.elements[1])
            .unwrap_err(),
        crate::self_weight::self_weight_case_content(&model, &LoadCfg::default()).unwrap_err(),
        generate_stories(&model, None).unwrap_err(),
    ] {
        assert!(error.contains("角R") || error.contains("外角"), "{error}");
    }
    assert!(generate_stories_with_opts(&model, &[], false, MassMethod::LumpedOnly).is_ok());
    model.sections[1].iy = 1e8;
    model.sections[1].iz = 1e7;
    model.sections[1].property_basis = SectionPropertyBasis::default();
    assert!(model.element_mass_properties(&model.elements[1]).is_ok());
    assert!(generate_stories(&model, None).is_ok());
}

#[test]
fn rounded_h_box_supplied_area_uses_shape_mass_but_saved_design_area() {
    use sepika_core::model::PropertyBasis;
    for shape in [
        SectionShape::SteelH {
            height: 400.0,
            width: 200.0,
            web_thick: 8.0,
            flange_thick: 13.0,
            root_r: Some(13.0),
        },
        SectionShape::SteelBox {
            height: 500.0,
            width: 300.0,
            thick: 10.0,
            horizontal_thick: 10.0,
            corner_r: Some(30.0),
        },
        steel_h_shape(),
    ] {
        let mut model = rounded_column_model();
        model.sections[0] = shape.to_section(SectionId(0), "保護A".into());
        model.sections[0].frame_use = Some(FrameSectionUse::Column);
        model.sections[0].material = Some(MaterialId(0));
        model.sections[0].area = 20000.0;
        model.sections[0].property_basis.area = PropertyBasis::Supplied;
        let p = model.element_mass_properties(&model.elements[0]).unwrap();
        let gen = generate_stories(&model, None).unwrap();
        assert!(
            (gen.stories[1].dynamic_mass.unwrap().mass_equiv_weight_n
                - p.mass_per_length * 1500.0 * GRAVITY_MM_S2)
                .abs()
                < 1e-8
        );
        assert!((gen.stories[1].seismic_weight.unwrap() - 78.5e-6 * 20000.0 * 1500.0).abs() < 1e-8);
        assert_eq!(model.sections[0].area, 20000.0);
        model.sections[0].shape = None;
        let direct = generate_stories(&model, None).unwrap();
        assert!(
            (direct.stories[1].dynamic_mass.unwrap().mass_equiv_weight_n
                - 7.85e-9 * 20000.0 * 1500.0 * GRAVITY_MM_S2)
                .abs()
                < 1e-8
        );
        let mut invalid = shape;
        match &mut invalid {
            SectionShape::SteelH { root_r, .. } => *root_r = Some(-1.0),
            SectionShape::SteelBox { corner_r, .. } => *corner_r = Some(-1.0),
            _ => unreachable!(),
        }
        model.sections[0].shape = Some(invalid);
        assert!(crate::self_weight::self_weight_case_content(&model, &LoadCfg::default()).is_err());
        assert!(generate_stories(&model, None).is_err());
    }
}

#[test]
fn test_damper_total_weight_is_common_for_design_and_physical_mass() {
    let len = 4000.0;
    let damper = DamperSpec {
        elem: ElemId(0),
        total_weight: 20000.0,
    };
    let cfg = LoadCfg {
        dampers: vec![damper],
        ..Default::default()
    };
    let model = single_beam_model(len, 7.85e-9, 90000.0, None, RigidZone::default(), Some(cfg));
    let gen = generate_stories(&model, None).unwrap();
    let design = 20000.0;
    assert!((gen.stories[1].seismic_weight.unwrap() - design / 2.0).abs() < 1e-6);
    let lumped = generate_stories_with_opts(&model, &[], true, MassMethod::LumpedOnly).unwrap();
    let mass_equiv = 20000.0;
    let m = lumped.rep_nodes[1].mass.expect("ダンパー質量が質点に残る");
    assert!(
        (m[0] - mass_equiv / 2.0 / GRAVITY_MM_S2).abs() < 1e-9 * (mass_equiv / 2.0 / GRAVITY_MM_S2),
        "ダンパー質量: {}",
        m[0]
    );
}

#[test]
fn test_wall_mass_consistent_between_density_and_case_paths() {
    use sepika_core::model::AreaLoad;

    let mut model = wall_model();
    model.wall_plates[0].loads = vec![AreaLoad {
        kind: "増打ち".into(),
        value: 5.0e-4,
    }];
    model.wall_plates[0].openings = vec![sepika_core::model::WallOpening {
        reinforcement: None,
        width: 1000.0,
        height: 500.0,
        offset: Some([1000.0, 2000.0]),
    }];

    let by_density = generate_stories_with_opts(&model, &[], true, MassMethod::LumpedOnly).unwrap();

    let (nodal, member) =
        crate::self_weight::self_weight_case_content(&model, &LoadCfg::default()).unwrap();
    model.load_cases.clear();
    model.load_cases.push(LoadCase {
        origin: Default::default(),
        kind: LoadCaseKind::Dead,
        id: LoadCaseId(0),
        name: "DL".into(),
        nodal,
        member,
    });
    let by_case =
        generate_stories_with_synced_self_weight(&model, &[LoadCaseId(0)], MassMethod::LumpedOnly)
            .unwrap();

    let masses = |gen: &StoryGenResult| {
        gen.rep_nodes
            .iter()
            .map(|n| n.mass.map(|m| m[0]).unwrap_or(0.0))
            .collect::<Vec<_>>()
    };
    let a = masses(&by_density);
    let b = masses(&by_case);
    assert_eq!(a.len(), b.len());
    assert!(
        a.iter().any(|m| *m > 0.0),
        "壁の動的質量が質点に残っていない"
    );
    for (i, (x, y)) in a.iter().zip(b.iter()).enumerate() {
        assert!(
            (x - y).abs() < 1e-9 * x.max(1.0),
            "node {i}: density={x} case={y}"
        );
    }
}

/// 二次部材（小梁）1 本のみを持つ 1 層モデル（主架構要素なし）。
/// 二次部材の自重は解析の質量行列（部材密度質量）に算入されないことの確認用。
fn secondary_beam_model() -> Model {
    let mut model = Model {
        stories: explicit_stories(&[0.0, 3000.0]),
        ..Default::default()
    };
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
        coord: [0.0, 0.0, 3000.0],
        restraint: Dof6Mask::FREE,
        mass: None,
        story: None,
        support_spring: None,
    });
    model.nodes.push(Node {
        id: NodeId(2),
        coord: [2000.0, 0.0, 3000.0],
        restraint: Dof6Mask::FREE,
        mass: None,
        story: None,
        support_spring: None,
    });
    model.sections.push(Section {
        frame_use: Some(FrameSectionUse::Beam),
        id: SectionId(0),
        name: "JOIST".into(),
        area: 5000.0,
        iy: 1.0e7,
        iz: 1.0e7,
        j: 1.0e7,
        depth: 200.0,
        width: 100.0,
        as_y: 4000.0,
        as_z: 4000.0,
        floor: None,
        panel_thickness: None,
        thickness: None,
        shape: None,
        material: Some(MaterialId(0)),
        rebar_material: None,
        shear_rebar_material: None,
        property_basis: Default::default(),
    });
    model.materials.push(Material {
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
        id: MaterialId(0),
        name: "S".into(),
        category: MaterialCategory::Steel,
        young: 205000.0,
        poisson: 0.3,
        density: 7.85e-9,
        shear: None,
        fc: None,
        fy: None,
    });
    let ends = sepika_core::model::SecondaryMemberEnds::Detached([
        model.nodes[1].coord,
        model.nodes[2].coord,
    ]);
    model.unassigned_beams.push(SecondaryMember {
        display_local_axis: None,
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        gravity_end_shares: None,
        post_distances: None,
        lateral_bracing_exclusions: None,
        id: sepika_core::ids::SecondaryMemberId(1),
        kind: SecondaryMemberKind::Beam,
        ends,
        section: Some(SectionId(0)),
        name: "G1".into(),
    });
    model.sections.push(Section {
        id: SectionId(1),
        name: "柱".into(),
        frame_use: Some(FrameSectionUse::Column),
        ..model.sections[0].clone()
    });
    for top in [1, 2] {
        let mut column = two_story_model().elements[0].clone();
        column.id = ElemId(model.elements.len() as u32);
        column.nodes = [NodeId(0), NodeId(top)].into_iter().collect();
        column.section = Some(SectionId(1));
        model.elements.push(column);
    }
    model
}

#[test]
fn test_master_mass_corrected_lumped_does_not_deduct_secondary_member_self_weight() {
    let model = secondary_beam_model();
    let gen = generate_stories_with_opts(&model, &[], true, MassMethod::CorrectedLumped).unwrap();
    assert_eq!(gen.rep_nodes.len(), 2, "基部の床の分を含む");

    let sw = 7.85e-9 * 5000.0 * 2000.0 * GRAVITY_MM_S2;
    let rep = &gen.rep_nodes[1];
    let mass = rep
        .mass
        .expect("二次部材の自重は控除されずそのまま質点質量になる");
    let expected_mt = sw / GRAVITY_MM_S2;
    assert!(
        (mass[0] - expected_mt).abs() < 1e-9 * expected_mt,
        "mt={} expected={}",
        mass[0],
        expected_mt
    );
}

#[test]
fn test_secondary_beam_steel_weight_factor_applies_to_design_and_mass() {
    let mut model = Model {
        stories: explicit_stories(&[0.0, 3000.0]),
        ..Default::default()
    };
    for (i, c) in [[0.0, 0.0, 0.0], [0.0, 0.0, 3000.0], [2000.0, 0.0, 3000.0]]
        .iter()
        .enumerate()
    {
        model.nodes.push(Node {
            id: NodeId(i as u32),
            coord: *c,
            restraint: if i == 0 {
                Dof6Mask::FIXED
            } else {
                Dof6Mask::FREE
            },
            mass: None,
            story: None,
            support_spring: None,
        });
    }
    let mk_section = |id: SectionId, name: &str, area: f64, usage| Section {
        frame_use: Some(usage),
        id,
        name: name.into(),
        area,
        iy: 1.0e7,
        iz: 1.0e7,
        j: 1.0e7,
        depth: 200.0,
        width: 100.0,
        as_y: 4000.0,
        as_z: 4000.0,
        floor: None,
        panel_thickness: None,
        thickness: None,
        shape: None,
        material: Some(MaterialId(0)),
        rebar_material: None,
        shear_rebar_material: None,
        property_basis: Default::default(),
    };
    model.sections.push(mk_section(
        SectionId(0),
        "JOIST",
        5000.0,
        FrameSectionUse::Beam,
    ));
    model.sections.push(mk_section(
        SectionId(1),
        "ZERO",
        0.0,
        FrameSectionUse::Column,
    ));
    model.materials.push(Material {
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
        id: MaterialId(0),
        name: "S".into(),
        category: MaterialCategory::Steel,
        young: 205000.0,
        poisson: 0.3,
        density: 7.85e-9,
        shear: None,
        fc: None,
        fy: None,
    });
    for (id, a, b) in [(0u32, 0u32, 1u32), (1, 0, 2)] {
        model.elements.push(ElementData {
            id: ElemId(id),
            kind: ElementKind::Beam,
            nodes: [NodeId(a), NodeId(b)].into_iter().collect(),
            section: Some(SectionId(1)),
            local_axis: LocalAxis {
                ref_vector: [1.0, 0.0, 0.0],
            },
            end_cond: [EndCondition::Fixed, EndCondition::Fixed],
            force_regime: ForceRegime::default(),
            rigid_zone: RigidZone::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        });
    }
    model.unassigned_beams.push(SecondaryMember {
        display_local_axis: None,
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        gravity_end_shares: None,
        post_distances: None,
        lateral_bracing_exclusions: None,
        id: sepika_core::ids::SecondaryMemberId(1),
        kind: SecondaryMemberKind::Beam,
        ends: sepika_core::model::SecondaryMemberEnds::Detached([
            model.nodes[1].coord,
            model.nodes[2].coord,
        ]),
        section: Some(SectionId(0)),
        name: "J".into(),
    });
    model.load_cfg = Some(LoadCfg {
        steel_weight_factor: 1.3,
        ..Default::default()
    });

    let (area, span, factor) = (5000.0, 2000.0, 1.3);
    let sm = &model.unassigned_beams[0];
    let design_udl = crate::floor::beam_self_weight_udl(&model, sm)
        .unwrap()
        .expect("設計自重");
    let mass_udl = crate::floor::beam_mass_equiv_udl(&model, sm)
        .unwrap()
        .expect("物理質量相当");
    assert!((design_udl - 78.5e-6 * area * factor).abs() < 1e-9 * design_udl);
    assert!((mass_udl - 7.85e-9 * area * GRAVITY_MM_S2 * factor).abs() < 1e-9 * mass_udl);

    let gen = generate_stories_with_opts(&model, &[], true, MassMethod::LumpedOnly).unwrap();
    let design = 78.5e-6 * area * factor * span;
    let sw = gen.stories[1].seismic_weight.expect("地震用重量");
    assert!(
        (sw - design).abs() < 1e-6 * design,
        "設計重量に factor が掛かっていない: {sw} expected={design}"
    );
    let physical_mass = 7.85e-9 * area * factor * span;
    let m = gen.rep_nodes[1].mass.expect("質点質量");
    assert!(
        (m[0] - physical_mass).abs() < 1e-9 * physical_mass,
        "物理質量に factor が掛かっていない: {} expected={physical_mass}",
        m[0]
    );
}

/// 2 本の並行大梁（いずれも材軸中間に節点を持たない 1 部材）を持ち、
/// その材軸位置 0.5 に小梁がアンカーするモデル。小梁の両端に一致する節点は無い。
fn secondary_beam_on_girder_midspan_model(with_beam: bool) -> Model {
    let mut model = Model {
        stories: explicit_stories(&[0.0, 3000.0]),
        ..Default::default()
    };
    for (i, (x, y, z)) in [
        (0.0, 0.0, 0.0),
        (0.0, 0.0, 3000.0),
        (4000.0, 0.0, 3000.0),
        (0.0, 4000.0, 3000.0),
        (4000.0, 4000.0, 3000.0),
    ]
    .into_iter()
    .enumerate()
    {
        model.nodes.push(Node {
            id: NodeId(i as u32),
            coord: [x, y, z],
            restraint: if i == 0 {
                Dof6Mask::FIXED
            } else {
                Dof6Mask::FREE
            },
            mass: None,
            story: None,
            support_spring: None,
        });
    }
    model.sections.push(Section {
        frame_use: Some(FrameSectionUse::Girder),
        id: SectionId(0),
        name: "G".into(),
        area: 8000.0,
        iy: 1.0e7,
        iz: 1.0e7,
        j: 1.0e7,
        depth: 300.0,
        width: 200.0,
        as_y: 4000.0,
        as_z: 4000.0,
        floor: None,
        panel_thickness: None,
        thickness: None,
        shape: None,
        material: Some(MaterialId(0)),
        rebar_material: None,
        shear_rebar_material: None,
        property_basis: Default::default(),
    });
    model.sections.push(Section {
        frame_use: Some(FrameSectionUse::Beam),
        id: SectionId(1),
        name: "J".into(),
        area: 5000.0,
        iy: 1.0e7,
        iz: 1.0e7,
        j: 1.0e7,
        depth: 200.0,
        width: 100.0,
        as_y: 4000.0,
        as_z: 4000.0,
        floor: None,
        panel_thickness: None,
        thickness: None,
        shape: None,
        material: Some(MaterialId(0)),
        rebar_material: None,
        shear_rebar_material: None,
        property_basis: Default::default(),
    });
    model.materials.push(Material {
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
        id: MaterialId(0),
        name: "S".into(),
        category: MaterialCategory::Steel,
        young: 205000.0,
        poisson: 0.3,
        density: 7.85e-9,
        shear: None,
        fc: None,
        fy: None,
    });
    for (id, (a, b), sec) in [
        (0u32, (1u32, 2u32), 0u32),
        (1, (3, 4), 0),
        (2, (1, 3), 0),
        (3, (2, 4), 0),
    ] {
        model.elements.push(ElementData {
            id: ElemId(id),
            kind: ElementKind::Beam,
            nodes: [NodeId(a), NodeId(b)].into_iter().collect(),
            section: Some(SectionId(sec)),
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
    if with_beam {
        model.unassigned_beams.push(SecondaryMember {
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
                    support: sepika_core::model::SupportMemberId::Primary(ElemId(1)),
                    position: 0.5,
                },
            ]),
            section: Some(SectionId(1)),
            name: "J0".into(),
        });
    }
    model
}

#[test]
fn test_secondary_member_on_midspan_is_seismic_weight_in_density_path() {
    let mut with = secondary_beam_on_girder_midspan_model(true);
    let without = secondary_beam_on_girder_midspan_model(false);
    with.sections[0].shape = Some(sepika_core::section_shape::SectionShape::SteelFlatBar {
        width: 200.0,
        thick: 300.0,
    });

    let sw = 78.5e-6 * 5000.0 * 3800.0;
    let gen_with = generate_stories_with_opts(&with, &[], true, MassMethod::default()).unwrap();
    let gen_without =
        generate_stories_with_opts(&without, &[], true, MassMethod::default()).unwrap();

    let upper = |gen: &StoryGenResult| gen.stories.last().unwrap().seismic_weight.unwrap();
    let delta = upper(&gen_with) - upper(&gen_without);
    assert!(
        (delta - sw).abs() < 1e-9 * sw.max(1.0),
        "小梁自重が階の地震用重量へ含まれない: delta={delta} expected={sw}"
    );
}

/// 基部(z=0, 固定)と上端(z=`len`, 自由)を結ぶ 1 部材の最小モデル。
/// 面控除・鉄骨割増率・付加線重量など「単一部材の自重」を検証する各テストの共通土台。
fn single_beam_model(
    len: f64,
    density: f64,
    area: f64,
    fc: Option<f64>,
    rigid_zone: RigidZone,
    load_cfg: Option<LoadCfg>,
) -> Model {
    let mut model = Model {
        stories: explicit_stories(&[0.0, len]),
        ..Default::default()
    };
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
        coord: [0.0, 0.0, len],
        restraint: Dof6Mask::FREE,
        mass: None,
        story: None,
        support_spring: None,
    });
    model.sections.push(Section {
        frame_use: Some(FrameSectionUse::Column),
        id: SectionId(0),
        name: "S".into(),
        area,
        iy: 1.0e8,
        iz: 1.0e8,
        j: 1.0e8,
        depth: 300.0,
        width: 300.0,
        as_y: 8000.0,
        as_z: 8000.0,
        floor: None,
        panel_thickness: None,
        thickness: None,
        shape: None,
        material: Some(MaterialId(0)),
        rebar_material: None,
        shear_rebar_material: None,
        property_basis: Default::default(),
    });
    model.materials.push(Material {
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
        id: MaterialId(0),
        name: "M".into(),
        category: if fc.is_some() {
            MaterialCategory::Concrete
        } else {
            MaterialCategory::Steel
        },
        young: 205000.0,
        poisson: 0.3,
        density,
        shear: None,
        fc,
        fy: None,
    });
    model.elements.push(ElementData {
        id: ElemId(0),
        kind: ElementKind::Beam,
        nodes: [NodeId(0), NodeId(1)].into_iter().collect(),
        section: Some(SectionId(0)),
        local_axis: LocalAxis {
            ref_vector: [1.0, 0.0, 0.0],
        },
        end_cond: [EndCondition::Fixed, EndCondition::Fixed],
        force_regime: ForceRegime::default(),
        rigid_zone,
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    });
    model.load_cfg = load_cfg;
    model
}

#[test]
fn test_static_reactions_match_hand_calculated_loads() {
    for (load, length, expected_i, expected_j, total, tolerance) in [
        (
            MemberLoadKind::Point {
                a: 1000.0,
                p: 800.0,
            },
            4000.0,
            600.0,
            200.0,
            800.0,
            1e-9,
        ),
        (
            MemberLoadKind::Distributed {
                a: 0.0,
                b: 6000.0,
                w1: 10.0,
                w2: 10.0,
            },
            6000.0,
            30000.0,
            30000.0,
            60000.0,
            1e-9,
        ),
        (
            MemberLoadKind::Distributed {
                a: 0.0,
                b: 4000.0,
                w1: 0.0,
                w2: 20.0,
            },
            4000.0,
            13333.333333333334,
            26666.666666666668,
            40000.0,
            1e-6,
        ),
    ] {
        let (ri, rj) = static_reactions(&load, length);
        assert!((ri - expected_i).abs() < tolerance, "load={load:?} ri={ri}");
        assert!((rj - expected_j).abs() < tolerance, "load={load:?} rj={rj}");
        assert!((ri + rj - total).abs() < tolerance, "load={load:?}");
    }
}

#[test]
fn test_member_load_reaction_distribution_end_to_end() {
    let mut model = Model {
        stories: explicit_stories(&[0.0, 3000.0]),
        sections: two_story_model().sections,
        materials: two_story_model().materials,
        ..Default::default()
    };
    model.materials[0].density = 0.;
    let coords = [
        [0.0, 0.0, 0.0],
        [4000.0, 0.0, 0.0],
        [0.0, 0.0, 3000.0],
        [4000.0, 0.0, 3000.0],
    ];
    for (i, c) in coords.iter().enumerate() {
        model.nodes.push(Node {
            id: NodeId(i as u32),
            coord: *c,
            restraint: if i < 2 {
                Dof6Mask::FIXED
            } else {
                Dof6Mask::FREE
            },
            mass: None,
            story: None,
            support_spring: None,
        });
    }
    model.elements.push(ElementData {
        id: ElemId(0),
        kind: ElementKind::Beam,
        nodes: [NodeId(2), NodeId(3)].into_iter().collect(),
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
    model.load_cases.push(LoadCase {
        origin: Default::default(),
        kind: Default::default(),
        id: LoadCaseId(0),
        name: "DL".into(),
        nodal: vec![],
        member: vec![MemberLoad::manual(
            ElemId(0),
            [0.0, 0.0, -1.0],
            MemberLoadKind::Distributed {
                a: 0.0,
                b: 4000.0,
                w1: 0.0,
                w2: 20.0,
            },
        )],
    });
    let gen = generate_stories(&model, Some(LoadCaseId(0))).unwrap();
    let rep = &gen.rep_nodes[1];
    assert!(
        (rep.coord[0] - 2666.666666666667).abs() < 1e-2,
        "Gx={}",
        rep.coord[0]
    );
}

#[test]
fn test_face_reduction_applies_only_to_concrete() {
    let len = 4000.0;
    let area = 90000.0;
    let density = 2.4e-9;
    let rz = RigidZone {
        face_i: Some(300.0),
        face_j: Some(300.0),
        ..Default::default()
    };

    let rc_model = single_beam_model(len, density, area, Some(24.0), rz, None);
    let rc = generate_stories(&rc_model, None).unwrap();
    let expected_rc = density * area * len * GRAVITY_MM_S2 / 2.0;
    assert!(
        (rc.stories[0].seismic_weight.unwrap() - expected_rc).abs() < 1e-6,
        "{}",
        rc.stories[0].seismic_weight.unwrap()
    );

    let steel_density = 7.85e-9;
    let s_model = single_beam_model(len, steel_density, area, None, rz, None);
    let s = generate_stories(&s_model, None).unwrap();
    let expected_s = 78.5e-6 * area * len / 2.0;
    assert!(
        (s.stories[0].seismic_weight.unwrap() - expected_s).abs() < 1e-6,
        "{}",
        s.stories[0].seismic_weight.unwrap()
    );
}

#[test]
fn test_face_reduction_applies_to_horizontal_concrete_beam() {
    // 柱のせいは梁の内法長に必要だが、柱の断面積があると梁以外の自重も加わる。
    let len = 6000.0;
    let area = 400.0 * 700.0;
    let density = 2.4e-9;
    let mut model = Model {
        stories: explicit_stories(&[0.0, 3000.0]),
        ..Default::default()
    };
    for (i, c) in [
        [0.0, 0.0, 0.0],
        [0.0, 0.0, 3000.0],
        [len, 0.0, 3000.0],
        [len, 0.0, 0.0],
    ]
    .iter()
    .enumerate()
    {
        model.nodes.push(Node {
            id: NodeId(i as u32),
            coord: *c,
            restraint: if c[2] == 0.0 {
                Dof6Mask::FIXED
            } else {
                Dof6Mask::FREE
            },
            mass: None,
            story: None,
            support_spring: None,
        });
    }
    model.sections.push(Section {
        frame_use: None,
        id: SectionId(0),
        name: "RC".into(),
        area,
        iy: 1.0e8,
        iz: 1.0e8,
        j: 1.0e8,
        depth: 700.0,
        width: 400.0,
        as_y: 0.0,
        as_z: 0.0,
        floor: None,
        panel_thickness: None,
        thickness: None,
        shape: None,
        material: Some(MaterialId(0)),
        rebar_material: None,
        shear_rebar_material: None,
        property_basis: Default::default(),
    });
    model.materials.push(Material {
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
        id: MaterialId(0),
        name: "Fc24".into(),
        category: MaterialCategory::Concrete,
        young: 22000.0,
        poisson: 0.2,
        density,
        shear: None,
        fc: Some(24.0),
        fy: None,
    });
    model.sections.push(Section {
        frame_use: None,
        id: SectionId(1),
        name: "柱(重量なし)".into(),
        area: 0.0,
        iy: 1.0e8,
        iz: 1.0e8,
        j: 1.0e8,
        depth: 800.0,
        width: 800.0,
        as_y: 0.0,
        as_z: 0.0,
        floor: None,
        panel_thickness: None,
        thickness: None,
        shape: None,
        material: Some(MaterialId(0)),
        rebar_material: None,
        shear_rebar_material: None,
        property_basis: Default::default(),
    });
    model.elements.push(ElementData {
        id: ElemId(0),
        kind: ElementKind::Beam,
        nodes: [NodeId(1), NodeId(2)].into_iter().collect(),
        section: Some(SectionId(0)),
        local_axis: LocalAxis {
            ref_vector: [0.0, 0.0, 1.0],
        },
        end_cond: [EndCondition::Fixed, EndCondition::Fixed],
        force_regime: ForceRegime::default(),
        rigid_zone: RigidZone::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    });
    for (id, a, b) in [(1u32, 0u32, 1u32), (2, 3, 2)] {
        model.elements.push(ElementData {
            id: ElemId(id),
            kind: ElementKind::Beam,
            nodes: [NodeId(a), NodeId(b)].into_iter().collect(),
            section: Some(SectionId(1)),
            local_axis: LocalAxis {
                ref_vector: [1.0, 0.0, 0.0],
            },
            end_cond: [EndCondition::Fixed, EndCondition::Fixed],
            force_regime: ForceRegime::default(),
            rigid_zone: RigidZone::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        });
    }

    model.sections[0].frame_use = Some(sepika_core::model::FrameSectionUse::Girder);
    model.sections[1].frame_use = Some(sepika_core::model::FrameSectionUse::Column);
    let mut column_shape = rc_rect_shape();
    if let SectionShape::RcColumnRect { b, d, .. } = &mut column_shape {
        *b = 800.0;
        *d = 800.0;
    }
    model.sections[1].shape = Some(column_shape);
    let gen = generate_stories(&model, None).unwrap();
    let eff_len = len - 400.0 - 400.0;
    let expected = density * area * eff_len * GRAVITY_MM_S2;
    assert!(
        (gen.stories[1].seismic_weight.unwrap() - expected).abs() < 1e-6,
        "w={} expected={}",
        gen.stories[1].seismic_weight.unwrap(),
        expected
    );
}

#[test]
fn test_steel_weight_factor_applies_only_to_steel() {
    let len = 4000.0;
    let area = 90000.0;
    let density = 7.85e-9;
    let cfg = LoadCfg {
        steel_weight_factor: 1.3,
        extra_line_weight: vec![],
        ..Default::default()
    };

    let steel_model = single_beam_model(
        len,
        density,
        area,
        None,
        RigidZone::default(),
        Some(cfg.clone()),
    );
    let steel = generate_stories(&steel_model, None).unwrap();
    let expected_steel = 78.5e-6 * area * len * 1.3 / 2.0;
    assert!(
        (steel.stories[0].seismic_weight.unwrap() - expected_steel).abs() < 1e-6,
        "{}",
        steel.stories[0].seismic_weight.unwrap()
    );

    let rc_model = single_beam_model(
        len,
        density,
        area,
        Some(24.0),
        RigidZone::default(),
        Some(cfg),
    );
    let rc = generate_stories(&rc_model, None).unwrap();
    let expected_rc = density * area * len * GRAVITY_MM_S2 / 2.0;
    assert!(
        (rc.stories[0].seismic_weight.unwrap() - expected_rc).abs() < 1e-6,
        "割増率はコンクリート材に適用しない: {}",
        rc.stories[0].seismic_weight.unwrap()
    );
}

#[test]
fn test_extra_line_weight_adds_to_self_weight() {
    let len = 4000.0;
    let area = 90000.0;
    let density = 7.85e-9;
    let cfg = LoadCfg {
        steel_weight_factor: 1.0,
        extra_line_weight: vec![(ElemId(0), 5.0)],
        ..Default::default()
    };
    let model = single_beam_model(len, density, area, None, RigidZone::default(), Some(cfg));
    let gen = generate_stories(&model, None).unwrap();
    let expected = (78.5e-6 * area * len + 5.0 * len) / 2.0;
    assert!(
        (gen.stories[1].seismic_weight.unwrap() - expected).abs() < 1e-6,
        "{}",
        gen.stories[1].seismic_weight.unwrap()
    );
}

/// 矩形壁(4000×3000, t=150)を上下 2 レベルの節点間に張った 1 層モデル。
fn wall_model() -> Model {
    let mut model = Model {
        stories: explicit_stories(&[0.0, 3000.0]),
        ..Default::default()
    };
    let coords = [
        [0.0, 0.0, 0.0],
        [4000.0, 0.0, 0.0],
        [4000.0, 0.0, 3000.0],
        [0.0, 0.0, 3000.0],
    ];
    for (i, c) in coords.iter().enumerate() {
        model.nodes.push(Node {
            id: NodeId(i as u32),
            coord: *c,
            restraint: if i < 2 {
                Dof6Mask::FIXED
            } else {
                Dof6Mask::FREE
            },
            mass: None,
            story: None,
            support_spring: None,
        });
    }
    model.sections.push(Section {
        frame_use: Some(FrameSectionUse::Wall),
        id: SectionId(0),
        name: "Wall".into(),
        area: 0.0,
        iy: 1.0,
        iz: 1.0,
        j: 1.0,
        depth: 0.0,
        width: 0.0,
        as_y: 0.0,
        as_z: 0.0,
        floor: None,
        panel_thickness: None,
        thickness: Some(150.0),
        shape: None,
        material: Some(MaterialId(0)),
        rebar_material: None,
        shear_rebar_material: None,
        property_basis: Default::default(),
    });
    model.materials.push(Material {
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
        id: MaterialId(0),
        name: "Fc24".into(),
        category: MaterialCategory::Concrete,
        young: 23000.0,
        poisson: 0.2,
        density: 2.4e-9,
        shear: None,
        fc: Some(24.0),
        fy: None,
    });
    let mut support = model.sections[0].clone();
    support.id = SectionId(1);
    support.name = "G".into();
    support.thickness = None;
    support.frame_use = Some(FrameSectionUse::Girder);
    let mut column = support.clone();
    column.id = SectionId(2);
    column.name = "C".into();
    column.frame_use = Some(FrameSectionUse::Column);
    column.shape = Some(rc_rect_shape());
    model.sections.push(support);
    model.sections.push(column);
    // 後から追加する断面付き部材とのID衝突を避けるため、境界支持材は100番台を使う。
    for (id, (a, b)) in [
        (100u32, (0u32, 1u32)),
        (101, (1, 2)),
        (102, (2, 3)),
        (103, (3, 0)),
    ] {
        model.elements.push(ElementData {
            id: ElemId(id),
            kind: ElementKind::Beam,
            nodes: [NodeId(a), NodeId(b)].into_iter().collect(),
            section: Some(SectionId(1 + id % 2)),
            local_axis: LocalAxis {
                ref_vector: if id % 2 == 0 {
                    [0.0, 0.0, 1.0]
                } else {
                    [1.0, 0.0, 0.0]
                },
            },
            end_cond: [EndCondition::Fixed, EndCondition::Fixed],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        });
    }
    model.add_enclosed_wall_plate_from_nodes(
        &[NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
        WallPlate {
            opening_height_uses_beam_tops: false,
            dl_support: Some(sepika_core::model::WallDlSupport::HeightMidpoint),
            self_weight_shares: Vec::new(),
            id: WallPlateId(0),
            section: Some(SectionId(0)),
            opening_weight: 0.0,
            openings: Vec::new(),
            loads: vec![],
            slit: Default::default(),
        },
    );
    model.wall_regions.push(WallRegion {
        id: WallRegionId(0),
        name: String::new(),
        boundary: vec![NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
        wall_plate_ids: vec![WallPlateId(0)],
        posts: Vec::new(),
    });
    model
}

#[test]
fn test_wall_finish_load_included_in_weight_and_corrected_lumped_mass() {
    use sepika_core::model::AreaLoad;

    let base = generate_stories(&wall_model(), None).unwrap();
    let mut model = wall_model();
    model.wall_plates[0].loads = vec![AreaLoad {
        kind: "増打ち".into(),
        value: 5.0e-4,
    }];
    let gen = generate_stories(&model, None).unwrap();

    // 壁の自重は四隅へ等分され、上端 2 節点分（1/2）だけが層の重量へ入る。
    // 面荷重分と躯体自重の比では、共通の内法面積が約分される。
    let w0 = base.stories[1].seismic_weight.unwrap();
    let w1 = gen.stories[1].seismic_weight.unwrap();
    let ratio = 5.0e-4 / (2.4e-9 * 150.0 * GRAVITY_MM_S2);
    assert!(
        ((w1 - w0) / w0 - ratio).abs() < 1e-9,
        "増分比={} expected={ratio}",
        (w1 - w0) / w0
    );
    let m0 = base.rep_nodes[1].mass.map(|m| m[0]).unwrap_or(0.0);
    let m1 = gen.rep_nodes[1].mass.map(|m| m[0]).unwrap_or(0.0);
    assert!(
        m1 > m0,
        "仕上げ・増打ちの質量が補正質点に残っていない: {m0} -> {m1}"
    );

    let dw = gen.stories[1].seismic_weight.unwrap() - base.stories[1].seismic_weight.unwrap();
    assert!(
        ((m1 - m0) - dw / GRAVITY_MM_S2).abs() / (dw / GRAVITY_MM_S2) < 1e-9,
        "質点質量の増分={} 期待={}",
        m1 - m0,
        dw / GRAVITY_MM_S2
    );
}

#[test]
fn test_steel_factor_below_unity_does_not_change_rc_wall_or_boundary_members() {
    let reference_model = wall_model();
    for factor in [0.25, 0.5, 0.980665, 1.5] {
        let mut model = wall_model();
        model.load_cfg = Some(LoadCfg {
            steel_weight_factor: factor,
            ..Default::default()
        });
        for element in &model.elements {
            let raw = model.element_mass_properties(element).unwrap();
            assert_eq!(
                model.analysis_element_mass_properties(element).unwrap(),
                raw,
                "RC の壁周辺材へ鋼材倍率を掛けてはいけない: factor={factor}, elem={}",
                element.id.0
            );
        }
        for method in [MassMethod::CorrectedLumped, MassMethod::LumpedOnly] {
            let reference =
                generate_stories_with_opts(&reference_model, &[], true, method).unwrap();
            let generated = generate_stories_with_opts(&model, &[], true, method).unwrap();
            for (actual, expected) in generated.stories.iter().zip(&reference.stories) {
                let actual_mass = actual.dynamic_mass.unwrap();
                let expected_mass = expected.dynamic_mass.unwrap();
                assert_eq!(actual_mass, expected_mass, "factor={factor}, {method:?}");
                assert_eq!(actual.seismic_weight, expected.seismic_weight);
            }
            for (actual, expected) in generated.rep_nodes.iter().zip(&reference.rep_nodes) {
                assert_eq!(actual.mass, expected.mass, "factor={factor}, {method:?}");
            }
        }
    }
}

#[test]
fn test_wall_self_weight_uses_clear_dimensions_of_boundary_members() {
    // 側柱せい500 mm、上下梁せい700 mmより、内法面積は (L−500)×(H−700) mm²。
    let mut model = wall_model();
    model.sections.truncate(1);
    model.sections.push(Section {
        frame_use: Some(FrameSectionUse::Column),
        id: SectionId(1),
        name: "C500".into(),
        area: 0.0, // 自重 0（壁重量のみを観測するため）
        iy: 1.0,
        iz: 1.0,
        j: 1.0,
        depth: 500.0,
        width: 500.0,
        as_y: 0.0,
        as_z: 0.0,
        floor: None,
        panel_thickness: None,
        thickness: None,
        shape: None,
        material: Some(MaterialId(0)),
        rebar_material: None,
        shear_rebar_material: None,
        property_basis: Default::default(),
    });
    model.sections.push(Section {
        frame_use: Some(FrameSectionUse::Girder),
        id: SectionId(2),
        name: "G400x700".into(),
        area: 0.0,
        iy: 1.0,
        iz: 1.0,
        j: 1.0,
        depth: 700.0,
        width: 400.0,
        as_y: 0.0,
        as_z: 0.0,
        floor: None,
        panel_thickness: None,
        thickness: None,
        shape: None,
        material: Some(MaterialId(0)),
        rebar_material: None,
        shear_rebar_material: None,
        property_basis: Default::default(),
    });
    model.sections[1].shape = Some(rc_rect_shape_with_size(500.0));
    model.sections[2].shape = Some(SectionShape::RcBeamRect {
        b: 400.0,
        d: 700.0,
        rebar: sepika_core::section_shape::RcBeamRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
            top: vec![3],
            bottom: vec![3],
            cover: 40.0,
            stirrup: sepika_core::section_shape::BeamStirrup {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs: 2,
            },
        },
    });
    for (i, sec) in [2, 1, 2, 1].into_iter().enumerate() {
        model.elements[i].section = Some(SectionId(sec));
        if i % 2 == 1 {
            model.elements[i].local_axis.ref_vector = [1.0, 0.0, 0.0];
        }
    }
    let gen = generate_stories(&model, None).unwrap();
    let (l, h) = (4000.0_f64, 3000.0_f64);
    let factor = ((l - 2.0 * 250.0) / l) * ((h - 2.0 * 350.0) / h);
    let w_total = 2.4e-9 * 150.0 * (l * h * factor) * GRAVITY_MM_S2;
    let expected = w_total / 2.0;
    model.wall_plates.clear();
    model.wall_regions.clear();
    model.wall_assignment_regions.regions.clear();
    let baseline = generate_stories(&model, None).unwrap();
    let actual =
        gen.stories[1].seismic_weight.unwrap() - baseline.stories[1].seismic_weight.unwrap();
    assert!(
        (actual - expected).abs() < 1e-6,
        "got={actual}, expected={expected}",
    );
}

#[test]
fn test_generate_stories_multi_sums_multiple_gravity_cases_and_dedupes() {
    let mut model = asymmetric_weight_model();
    model.load_cases.push(LoadCase {
        origin: Default::default(),
        kind: Default::default(),
        id: LoadCaseId(1),
        name: "LL".into(),
        nodal: vec![NodalLoad::manual(
            NodeId(2),
            [0.0, 0.0, -10000.0, 0.0, 0.0, 0.0],
        )],
        member: vec![],
    });

    let gen = generate_stories_multi(&model, &[LoadCaseId(0), LoadCaseId(1)]).unwrap();
    assert_eq!(gen.stories[1].seismic_weight, Some(410000.0));

    let gen_dup =
        generate_stories_multi(&model, &[LoadCaseId(0), LoadCaseId(0), LoadCaseId(1)]).unwrap();
    assert_eq!(gen_dup.stories[1].seismic_weight, Some(410000.0));
}

#[test]
fn test_generate_stories_with_opts_self_weight_via_case_matches_density() {
    let mut model = two_story_model();

    let by_density = generate_stories(&model, None).unwrap();

    model.load_cases.clear();
    let (nodal, member) =
        crate::self_weight::self_weight_case_content(&model, &LoadCfg::default()).unwrap();
    model.load_cases.push(LoadCase {
        origin: Default::default(),
        kind: LoadCaseKind::Dead,
        id: LoadCaseId(0),
        name: "DL".into(),
        nodal,
        member,
    });
    let by_case =
        generate_stories_with_opts(&model, &[LoadCaseId(0)], false, MassMethod::default()).unwrap();

    assert_eq!(by_density.stories.len(), by_case.stories.len());
    for (a, b) in by_density.stories.iter().zip(by_case.stories.iter()) {
        let (wa, wb) = (a.seismic_weight.unwrap(), b.seismic_weight.unwrap());
        assert!(
            (wa - wb).abs() < 1e-6 * wa.max(1.0),
            "story {} weight density={} case={}",
            a.name,
            wa,
            wb
        );
    }

    let doubled =
        generate_stories_with_opts(&model, &[LoadCaseId(0)], true, MassMethod::default()).unwrap();
    let w1 = by_density.stories[0].seismic_weight.unwrap();
    assert!(
        (doubled.stories[0].seismic_weight.unwrap() - 2.0 * w1).abs() < 1e-6 * w1,
        "自重をケースと密度の両方から算入すると 2 倍になるはず"
    );
}

#[test]
fn gravity_cases_only_rejects_invalid_wall_attributes() {
    let mut model = two_columns_with_dl_model();
    for id in [model.elements[0].id, ElemId(99)] {
        model.wall_attrs = vec![sepika_core::model::WallAttr {
            elem: id,
            opening_area: 100_000.0,
            opening_weight: 0.0,
            slit: Default::default(),
            openings: vec![],
            finish_intensity: 0.0,
        }];
        let error =
            generate_stories_with_opts(&model, &[LoadCaseId(0)], false, MassMethod::LumpedOnly)
                .unwrap_err();
        assert!(error.contains("壁属性"), "{error}");
        assert!(error.contains(&format!("部材 {}", id.0)), "{error}");
    }
}

#[test]
fn test_gravity_cases_only_uses_case_content_without_replacement() {
    let model = two_columns_with_dl_model();

    for mm in [MassMethod::CorrectedLumped, MassMethod::LumpedOnly] {
        let gen = generate_stories_with_opts(&model, &[], false, mm).unwrap();
        for rep in &gen.rep_nodes {
            assert!(
                rep.mass.is_none_or(|m| m[0] >= 0.0),
                "重力ケースが無いのに質点質量が生じた: {:?}",
                rep.mass
            );
        }
        for s in &gen.stories {
            assert_eq!(s.seismic_weight, Some(0.0));
        }
    }

    for kind in [LoadCaseKind::Other, LoadCaseKind::Dead] {
        let mut model = model.clone();
        model.load_cases[0].kind = kind;
        let gen =
            generate_stories_with_opts(&model, &[LoadCaseId(0)], false, MassMethod::LumpedOnly)
                .unwrap();
        let top = gen.rep_nodes[1].mass.expect("DL 節点荷重分の質点質量");
        let expected = 400000.0 / GRAVITY_MM_S2;
        assert!(
            (top[0] - expected).abs() < 1e-9 * expected,
            "モデル自重が差し引かれた: mt={} expected={}",
            top[0],
            expected
        );
        for rep in &gen.rep_nodes {
            if let Some(m) = rep.mass {
                assert!(m[0] >= 0.0, "負の質点質量: {}", m[0]);
            }
        }
    }
}

#[test]
fn test_synced_self_weight_mass_methods_agree() {
    let mut model = two_story_model();
    model.load_cases.clear();
    let (nodal, member) =
        crate::self_weight::self_weight_case_content(&model, &LoadCfg::default()).unwrap();
    model.load_cases.push(LoadCase {
        origin: Default::default(),
        kind: LoadCaseKind::Dead,
        id: LoadCaseId(0),
        name: "DL".into(),
        nodal,
        member,
    });

    let corrected = generate_stories_with_synced_self_weight(
        &model,
        &[LoadCaseId(0)],
        MassMethod::CorrectedLumped,
    )
    .unwrap();
    let lumped =
        generate_stories_with_synced_self_weight(&model, &[LoadCaseId(0)], MassMethod::LumpedOnly)
            .unwrap();
    let sum_mass = |gen: &StoryGenResult| {
        gen.rep_nodes
            .iter()
            .filter_map(|n| n.mass)
            .map(|m| m[0])
            .sum::<f64>()
    };
    let matrix = main_frame_matrix_mass_equiv(&model) / GRAVITY_MM_S2;
    let corrected_total = sum_mass(&corrected) + matrix;
    let lumped_total = sum_mass(&lumped);
    assert!(
        (corrected_total - lumped_total).abs() < 1e-9 * lumped_total.max(1.0),
        "両方式の総動的質量が一致しない: corrected={corrected_total} lumped={lumped_total}"
    );
}

#[test]
fn test_synced_self_weight_steel_mass_is_physical() {
    let (len, area) = (4000.0, 90000.0);
    let mut model = single_beam_model(len, 7.85e-9, area, None, RigidZone::default(), None);
    let (nodal, member) =
        crate::self_weight::self_weight_case_content(&model, &LoadCfg::default()).unwrap();
    model.load_cases.push(LoadCase {
        origin: Default::default(),
        kind: LoadCaseKind::Dead,
        id: LoadCaseId(0),
        name: "DL".into(),
        nodal,
        member,
    });

    let gen =
        generate_stories_with_synced_self_weight(&model, &[LoadCaseId(0)], MassMethod::LumpedOnly)
            .unwrap();
    let physical_half = 7.85e-9 * area * len * GRAVITY_MM_S2 / 2.0;
    let m = gen.rep_nodes[1].mass.expect("自重同期済み DL の質点質量");
    assert!(
        (m[0] - physical_half / GRAVITY_MM_S2).abs() < 1e-9 * (physical_half / GRAVITY_MM_S2),
        "動的質量が 7.85 ベースでない: {}",
        m[0]
    );
    assert!(
        gen.stories[1].seismic_weight.unwrap() / GRAVITY_MM_S2 > m[0],
        "設計重量ベースの地震用重量が物理質量を下回らない"
    );
}

#[test]
fn test_synced_self_weight_rejects_case_without_self_weight() {
    let mut model = two_columns_with_dl_model();
    model.load_cases.clear();
    model.load_cases.push(LoadCase {
        origin: Default::default(),
        kind: LoadCaseKind::Dead,
        id: LoadCaseId(0),
        name: "DL".into(),
        nodal: vec![],
        member: vec![],
    });

    for mm in [MassMethod::CorrectedLumped, MassMethod::LumpedOnly] {
        let err =
            generate_stories_with_synced_self_weight(&model, &[LoadCaseId(0)], mm).unwrap_err();
        assert!(
            err.contains("重力ケースに想定した自重が含まれていません"),
            "{err}"
        );
    }

    assert!(generate_stories_with_synced_self_weight(&model, &[], MassMethod::LumpedOnly).is_err());
}

#[test]
fn test_wall_opening_deduction_and_opening_weight() {
    let mut model = wall_model();
    model.wall_plates[0].openings = vec![sepika_core::model::WallOpening {
        reinforcement: None,
        width: 1000.0,
        height: 1000.0,
        offset: Some([1000.0, 500.0]),
    }];
    model.wall_plates[0].opening_weight = 5000.0;
    let weight = model.wall_weight(&model.wall_plates[0]).unwrap();
    let expected = 2.4e-9 * 150.0 * 11_000_000.0 * GRAVITY_MM_S2 + 5000.0;
    assert!((weight.totals.design_n - expected).abs() < 1e-6);
    let error = generate_stories(&model, None).unwrap_err();
    assert!(error.contains("壁版 0") && error.contains("開口部重量"));
}

#[test]
fn test_wall_opening_larger_than_body_is_rejected() {
    let mut model = wall_model();
    model.wall_plates[0].openings = vec![sepika_core::model::WallOpening {
        reinforcement: None,
        width: 6000.0,
        height: 4000.0,
        offset: Some([0.0, 0.0]),
    }];
    assert!(generate_stories(&model, None)
        .unwrap_err()
        .contains("躯体実領域の外側"));
}

#[test]
fn test_wall_slits_preserve_geometric_story_weight() {
    let generated = generate_stories(&wall_model(), None).unwrap();
    assert_eq!(generated.stories.len(), 2, "基部の床 + 上の床");
    let base = generated.stories[1].seismic_weight.unwrap();
    let w_total = 2.4e-9 * 150.0 * (4000.0 * 3000.0) * GRAVITY_MM_S2;
    assert!((base - w_total / 2.0).abs() < 1e-6);
    for (column_face, beam_face) in [
        ([true, true], [false, false]),
        ([false, false], [true, false]),
        ([false, false], [false, true]),
    ] {
        let mut model = wall_model();
        model.wall_plates[0].slit.column_face = column_face;
        model.wall_plates[0].slit.beam_face = beam_face;
        let generated = generate_stories(&model, None).unwrap();
        for story in &generated.stories {
            assert!(
                (story.seismic_weight.unwrap() - w_total / 2.0).abs() < 1e-6,
                "column={column_face:?} beam={beam_face:?} story={}",
                story.id.0
            );
        }
        assert!((generated.stories[1].seismic_weight.unwrap() - base).abs() < 1e-9);
    }
}

#[test]
fn test_damper_zero_total_weight_excludes_section_weight() {
    let len = 4000.0;
    let damper = DamperSpec {
        elem: ElemId(0),
        total_weight: 0.0,
    };
    let cfg = LoadCfg {
        dampers: vec![damper],
        ..Default::default()
    };
    let model = single_beam_model(len, 7.85e-9, 90000.0, None, RigidZone::default(), Some(cfg));
    let gen = generate_stories(&model, None).unwrap();
    let w = 0.0;
    let expected = w / 2.0;
    assert!(
        (gen.stories[1].seismic_weight.unwrap() - expected).abs() < 1e-6,
        "{}",
        gen.stories[1].seismic_weight.unwrap()
    );
    let naive = 7.85e-9 * 90000.0 * len * GRAVITY_MM_S2 / 2.0;
    assert!((gen.stories[1].seismic_weight.unwrap() - naive).abs() > 1.0);
}

#[test]
fn test_finish_area_weight_column_perimeter_four_side() {
    // single_beam_model は鉛直材(柱)。φ=2(b+D)、b=D=300 (helper内の断面固定値)。
    let len = 4000.0;
    let area = 90000.0;
    let density = 7.85e-9;
    let wf = 0.002;
    let cfg = LoadCfg {
        finish_area_weight: vec![(ElemId(0), wf)],
        ..Default::default()
    };
    let model = single_beam_model(len, density, area, None, RigidZone::default(), Some(cfg));
    let gen = generate_stories(&model, None).unwrap();
    let phi = 2.0 * (300.0 + 300.0);
    let expected = (78.5e-6 * area * len + wf * phi * len) / 2.0;
    assert!(
        (gen.stories[1].seismic_weight.unwrap() - expected).abs() < 1e-6,
        "{}",
        gen.stories[1].seismic_weight.unwrap()
    );
}

fn column_finish_model() -> Model {
    use sepika_core::model::FrameSectionUse;
    use sepika_core::section_shape::{RcRectColumnRebar, RectColumnHoop, SectionShape};
    let mut model = single_beam_model(
        3000.0,
        2.4e-9,
        350000.0,
        Some(24.0),
        Default::default(),
        None,
    );
    model.stories = generate_stories(&model, None).unwrap().stories;
    model.stories.push(Story {
        wall_weights: Vec::new(),
        id: StoryId(2),
        name: "RF".into(),
        elevation: Some(6000.0),
        ..model.stories[1].clone()
    });
    model.sections[0].frame_use = Some(FrameSectionUse::Column);
    model.sections[0].shape = Some(SectionShape::RcColumnRect {
        b: 500.0,
        d: 700.0,
        rebar: RcRectColumnRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
            x: vec![],
            y: vec![],
            cover: 40.0,
            hoop: RectColumnHoop {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs_x: 2,
                legs_y: 2,
            },
        },
    });
    model
}

fn line_weights(model: &Model) -> Vec<f64> {
    enumerate_self_weight(model, &model.load_cfg.clone().unwrap_or_default())
        .unwrap()
        .into_iter()
        .filter_map(|item| match item {
            SelfWeightItem::Line { load, .. } => Some(load),
            _ => None,
        })
        .collect()
}

#[test]
fn 明示非線形線材は混在接続でもbeamとdl階重量物理質量が一致する() {
    use sepika_core::model::{FireproofKind, FrameSectionUse};
    let mut rc = column_finish_model();
    rc.stories[1].column_finish_area_weight = 0.001;
    let mut steel = fireproof_model(
        SectionShape::SteelBox {
            height: 400.0,
            width: 300.0,
            thick: 12.0,
            horizontal_thick: 12.0,
            corner_r: Some(0.0),
        },
        FrameSectionUse::Column,
    );
    steel.stories[1].fireproof.steel_kind = FireproofKind::Spray;
    steel.stories[1].fireproof.steel_column_area_weight = 0.001;
    steel.load_cfg.as_mut().unwrap().finish_area_weight = vec![(ElemId(0), 0.002)];
    let mut lower_columns = two_story_model();
    lower_columns.materials[0].category = MaterialCategory::Concrete;
    lower_columns.materials[0].fc = Some(24.0);
    lower_columns.materials[0].density = 2.4e-9;
    lower_columns.sections[0].shape = Some(rc_rect_shape_with_size(300.0));
    for baseline in [
        rc,
        steel,
        rc_base_column_with_base_beam_model(),
        rc_beam_with_slab_model(),
        lower_columns,
        wall_model(),
    ] {
        let cfg = baseline.load_cfg.clone().unwrap_or_default();
        let expected_dl = crate::self_weight::self_weight_case_content(&baseline, &cfg).unwrap();
        assert!(!expected_dl.0.is_empty() || !expected_dl.1.is_empty());
        let kind = ElementKind::Beam;
        for mixed in [false, true] {
            let mut model = baseline.clone();
            for (i, elem) in model.elements.iter_mut().enumerate() {
                if elem.kind == ElementKind::Beam && (!mixed || i % 2 == 0) {
                    elem.kind = kind;
                }
            }
            let dl = crate::self_weight::self_weight_case_content(&model, &cfg).unwrap();
            assert_eq!(dl, expected_dl, "{kind:?} mixed={mixed}");
            for method in [MassMethod::CorrectedLumped, MassMethod::LumpedOnly] {
                let expected = generate_stories_with_opts(&baseline, &[], true, method).unwrap();
                let direct = generate_stories_with_opts(&model, &[], true, method).unwrap();
                assert_eq!(direct.stories, expected.stories);
                assert_eq!(direct.rep_nodes, expected.rep_nodes);
                model.load_cases = vec![LoadCase {
                    origin: Default::default(),
                    id: LoadCaseId(0),
                    name: "DL".into(),
                    kind: LoadCaseKind::Dead,
                    nodal: dl.0.clone(),
                    member: dl.1.clone(),
                }];
                let synced =
                    generate_stories_with_synced_self_weight(&model, &[LoadCaseId(0)], method)
                        .unwrap();
                for (a, b) in direct.stories.iter().zip(&synced.stories) {
                    assert!((a.seismic_weight.unwrap() - b.seismic_weight.unwrap()).abs() < 1e-6);
                    let (a, b) = (a.dynamic_mass.unwrap(), b.dynamic_mass.unwrap());
                    assert!((a.mass_equiv_weight_n - b.mass_equiv_weight_n).abs() < 1e-6);
                    assert!((a.inertia_t_mm2 - b.inertia_t_mm2).abs() < 1e-6);
                    for d in 0..2 {
                        assert!((a.center_xy_mm[d] - b.center_xy_mm[d]).abs() < 1e-8);
                    }
                }
            }
        }
    }
}

#[test]
fn ダンパー総重量の不正入力と参照は診断する() {
    let baseline = single_beam_model(4000.0, 7.85e-9, 90000.0, None, RigidZone::default(), None);
    for weight in [-1.0, f64::NAN, f64::INFINITY] {
        let cfg = LoadCfg {
            dampers: vec![DamperSpec {
                elem: ElemId(0),
                total_weight: weight,
            }],
            ..Default::default()
        };
        assert!(
            crate::self_weight::self_weight_case_content(&baseline, &cfg)
                .unwrap_err()
                .contains("総重量が不正")
        );
    }
    let valid = DamperSpec {
        elem: ElemId(0),
        total_weight: 100.0,
    };
    for case in 0..5 {
        let mut model = baseline.clone();
        let mut cfg = LoadCfg {
            dampers: vec![valid.clone()],
            ..Default::default()
        };
        match case {
            0 => cfg.dampers[0].elem = ElemId(999),
            1 => cfg.dampers.push(valid.clone()),
            2 => model.elements[0].kind = ElementKind::NodalSpring,
            3 => model.elements[0].nodes.pop().map(|_| ()).unwrap(),
            _ => model.elements[0].nodes[1] = NodeId(999),
        }
        assert!(crate::self_weight::self_weight_case_content(&model, &cfg).is_err());
    }
    let mut explicit = baseline;
    explicit.elements[0].kind = ElementKind::Damper;
    assert!(
        crate::self_weight::self_weight_case_content(&explicit, &LoadCfg::default())
            .unwrap_err()
            .contains("総重量が未設定")
    );
}

fn fireproof_model(shape: SectionShape, usage: sepika_core::model::FrameSectionUse) -> Model {
    let mut model = column_finish_model();
    {
        model.materials[0].category = MaterialCategory::Steel;
        model.materials[0].fc = None;
        model.materials[0].density = 7.85e-9;
        model.materials[0].name = "SN400B".into();
    }
    let old = model.sections[0].clone();
    model.sections[0] = shape.to_section(SectionId(0), "被覆対象".into());
    model.sections[0].material = old.material;
    model.sections[0].frame_use = Some(usage);
    model.load_cfg = Some(LoadCfg {
        steel_weight_factor: 1.9,
        extra_line_weight: vec![(ElemId(0), 0.4)],
        ..Default::default()
    });
    model
}

#[test]
fn ハンチの鋼材と被覆と仕上げを個別に積算し割増は鋼材だけに適用する() {
    use sepika_core::model::{
        FireproofKind, GirderEnd, GirderEndProfile, ProfileAlignment, ProfileLength, StoryFireproof,
    };
    let shape = |height| SectionShape::SteelH {
        height,
        width: 200.,
        web_thick: 10.,
        flange_thick: 16.,
        root_r: Some(0.),
    };
    let mut m = fireproof_model(shape(400.), FrameSectionUse::Girder);
    m.nodes[0].coord = [0., 0., 3000.];
    m.nodes[1].coord = [6000., 0., 3000.];
    m.stories = explicit_stories(&[3000., 6000.]);
    m.stories[0].fireproof = StoryFireproof {
        steel_kind: FireproofKind::Board,
        steel_beam_area_weight: 0.001,
        steel_column_area_weight: 0.,
    };
    m.load_cfg.as_mut().unwrap().finish_area_weight = vec![(ElemId(0), 0.0001)];
    m.girder_profiles.push(GirderEndProfile {
        story: StoryId(0),
        symbol: m.sections[0].name.clone(),
        end: GirderEnd::I,
        from_face: false,
        shape: Some(shape(600.)),
        splice: None,
        constant: ProfileLength::Mm(1000.),
        haunch: ProfileLength::Mm(1000.),
        alignment: ProfileAlignment::Top,
    });
    let cfg = m.load_cfg.as_ref().unwrap();
    let mut totals = [0.; 3];
    for item in enumerate_self_weight(&m, cfg).unwrap() {
        let SelfWeightItem::Girder {
            design,
            physical,
            body,
            ..
        } = item
        else {
            panic!()
        };
        for (sum, load) in totals.iter_mut().zip([design, physical, body]) {
            let (i, j) = static_reactions(&load, 6000.);
            *sum += i + j;
        }
    }
    // 鋼材 63,480,000 mm³。被覆 7,800 N、仕上げ 660 N、付加線重量 2,400 N。
    for (value, expected) in totals
        .into_iter()
        .zip([20328.042, 20144.97740793, 9284.97740793])
    {
        assert!((value - expected).abs() < 1e-6, "{value} ≠ {expected}");
    }
    let mut unsupported = m.clone();
    if let Some(SectionShape::SteelH { web_thick, .. }) = &mut unsupported.girder_profiles[0].shape
    {
        *web_thick = 12.;
    }
    assert!(enumerate_self_weight(&unsupported, cfg)
        .err()
        .unwrap()
        .contains("板厚"));
}

#[test]
fn 角形鋼管の幅とせいが変わるハンチと反対端の段差を自重に含める() {
    use sepika_core::model::{GirderEnd, GirderEndProfile, ProfileAlignment, ProfileLength};
    let shape = |height, width| SectionShape::SteelBox {
        height,
        width,
        thick: 10.,
        horizontal_thick: 10.,
        corner_r: Some(30.),
    };
    let mut m = fireproof_model(shape(400., 200.), FrameSectionUse::Girder);
    m.nodes[0].coord = [0., 0., 3000.];
    m.nodes[1].coord = [6000., 0., 3000.];
    m.stories = explicit_stories(&[3000., 6000.]);
    let reactions = |model: &Model| {
        let (nodes, loads) =
            crate::self_weight::self_weight_case_content(model, model.load_cfg.as_ref().unwrap())
                .unwrap();
        assert!(nodes.is_empty());
        loads.iter().fold((0., 0.), |(i, j), load| {
            let (a, b) = static_reactions(&load.kind, 6000.);
            (i + a, j + b)
        })
    };
    let (i0, j0) = reactions(&m);
    for (end, section, length_mm, haunch_mm) in [
        (GirderEnd::I, shape(600., 300.), 1000., 1000.),
        (GirderEnd::J, shape(500., 200.), 500., 0.),
    ] {
        m.girder_profiles.push(GirderEndProfile {
            story: StoryId(0),
            symbol: m.sections[0].name.clone(),
            end,
            from_face: false,
            shape: Some(section),
            splice: None,
            constant: ProfileLength::Mm(length_mm),
            haunch: ProfileLength::Mm(haunch_mm),
            alignment: ProfileAlignment::Top,
        });
    }
    let (i, j) = reactions(&m);
    // 追加体積は順に 6、3、1 L。i 端まわりの体積一次モーメントは 12.75 L·m。
    assert!((i + j - i0 - j0 - 1491.5).abs() < 1e-6);
    assert!((j - j0 - 316.94375).abs() < 1e-6);
}

#[test]
fn fireproof_shapes_roles_and_weight_paths_agree_without_steel_markup() {
    use sepika_core::model::{FireproofKind, FrameSectionUse, StoryFireproof};
    let pi = std::f64::consts::PI;
    let shapes = [
        (
            SectionShape::SteelFlatBar {
                width: 200.0,
                thick: 20.0,
            },
            440.0,
            440.0,
        ),
        (
            SectionShape::SteelRoundBar { dia: 200.0 },
            pi * 200.0,
            pi * 200.0,
        ),
        (
            SectionShape::SteelH {
                height: 400.0,
                width: 200.0,
                web_thick: 8.0,
                flange_thick: 13.0,
                root_r: Some(13.0),
            },
            1584.0 - (8.0 - 2.0 * pi) * 13.0,
            1200.0,
        ),
        (
            SectionShape::SteelBox {
                height: 400.0,
                width: 300.0,
                thick: 12.0,
                horizontal_thick: 12.0,
                corner_r: Some(30.0),
            },
            1400.0 - (8.0 - 2.0 * pi) * 30.0,
            1400.0,
        ),
        (
            SectionShape::SteelPipe {
                outer_dia: 400.0,
                thick: 12.0,
            },
            pi * 400.0,
            pi * 400.0,
        ),
    ];
    for (shape, surface, envelope) in shapes {
        for usage in [FrameSectionUse::Column, FrameSectionUse::Girder] {
            for coating in [
                FireproofKind::None,
                FireproofKind::Spray,
                FireproofKind::Board,
            ] {
                let mut model = fireproof_model(shape.clone(), usage);
                model.nodes[1].coord[0] = 4000.0;
                let baseline = model.clone();
                let baseline_items =
                    enumerate_self_weight(&baseline, baseline.load_cfg.as_ref().unwrap()).unwrap();
                let (base_load, base_mass) = match baseline_items[0] {
                    SelfWeightItem::Line {
                        load, mass_equiv, ..
                    } => (load, mass_equiv),
                    _ => panic!("線材"),
                };
                model.stories[1].fireproof = StoryFireproof {
                    steel_kind: coating,
                    steel_column_area_weight: 0.001,
                    steel_beam_area_weight: 0.002,
                };
                let q = if usage == FrameSectionUse::Column {
                    0.001
                } else {
                    0.002
                };
                let p = match coating {
                    FireproofKind::None => 0.0,
                    FireproofKind::Spray => surface,
                    FireproofKind::Board => envelope,
                };
                let expected_extra = q * p * 5000.0;
                let items =
                    enumerate_self_weight(&model, model.load_cfg.as_ref().unwrap()).unwrap();
                let (load, mass) = match items[0] {
                    SelfWeightItem::Line {
                        load, mass_equiv, ..
                    } => (load, mass_equiv),
                    _ => panic!("線材"),
                };
                assert!((load - base_load - expected_extra).abs() < 1e-7);
                assert!((mass - base_mass - expected_extra).abs() < 1e-7);
                let (nodal, member) = crate::self_weight::self_weight_case_content(
                    &model,
                    model.load_cfg.as_ref().unwrap(),
                )
                .unwrap();
                let dl = nodal.iter().map(|l| -l.values[2]).sum::<f64>()
                    + member
                        .iter()
                        .map(|l| match l.kind {
                            MemberLoadKind::Distributed { a, b, w1, w2 } => {
                                (b - a) * (w1 + w2) / 2.0
                            }
                            MemberLoadKind::Point { p, .. } => p,
                        })
                        .sum::<f64>();
                assert!((dl - load).abs() < 1e-7);
                let generated = generate_stories(&model, None).unwrap();
                assert!(
                    (generated
                        .stories
                        .iter()
                        .map(|s| s.seismic_weight.unwrap())
                        .sum::<f64>()
                        - load)
                        .abs()
                        < 1e-7
                );
                assert!(
                    (generated
                        .stories
                        .iter()
                        .map(|s| s.dynamic_mass.unwrap().mass_equiv_weight_n)
                        .sum::<f64>()
                        - mass)
                        .abs()
                        < 1e-7
                );
                model.load_cases = vec![LoadCase {
                    origin: Default::default(),
                    id: LoadCaseId(0),
                    name: "DL".into(),
                    kind: LoadCaseKind::Dead,
                    nodal,
                    member,
                }];
                let synced = generate_stories_with_synced_self_weight(
                    &model,
                    &[LoadCaseId(0)],
                    MassMethod::default(),
                )
                .unwrap();
                assert!(
                    (synced
                        .stories
                        .iter()
                        .map(|s| s.seismic_weight.unwrap())
                        .sum::<f64>()
                        - load)
                        .abs()
                        < 1e-7
                );
                assert!(
                    (synced
                        .stories
                        .iter()
                        .map(|s| s.dynamic_mass.unwrap().mass_equiv_weight_n)
                        .sum::<f64>()
                        - mass)
                        .abs()
                        < 1e-7
                );
                assert_eq!(generated.stories[1].fireproof, model.stories[1].fireproof);
                model.elements[0].nodes.reverse();
                assert!((line_weights(&model)[0] - load).abs() < 1e-7);
            }
        }
    }
}

#[test]
fn fireproof_story_difference_and_exclusions() {
    use sepika_core::model::{FireproofKind, FrameSectionUse, StoryFireproof};
    let shape = SectionShape::SteelPipe {
        outer_dia: 400.0,
        thick: 12.0,
    };
    let mut model = fireproof_model(shape, FrameSectionUse::Column);
    model.stories[1].fireproof = StoryFireproof {
        steel_kind: FireproofKind::Spray,
        steel_column_area_weight: 0.001,
        steel_beam_area_weight: 0.002,
    };
    model.stories[2].fireproof = StoryFireproof {
        steel_column_area_weight: 0.003,
        ..model.stories[1].fireproof
    };
    let first = crate::fireproof::primary_line_weight(&model, &model.elements[0]).unwrap();
    assert!((first - 0.001 * std::f64::consts::PI * 400.0).abs() < 1e-9);
    model.nodes[1].coord[2] = 4500.0;
    assert!(
        (crate::fireproof::primary_line_weight(&model, &model.elements[0]).unwrap() - first * 3.0)
            .abs()
            < 1e-9
    );
    model.sections[0].frame_use = Some(FrameSectionUse::Brace);
    assert_eq!(
        crate::fireproof::primary_line_weight(&model, &model.elements[0]).unwrap(),
        0.0
    );
    model.sections[0].frame_use = Some(FrameSectionUse::Column);
    model.elements[0].kind = ElementKind::Brace;
    assert_eq!(
        crate::fireproof::primary_line_weight(&model, &model.elements[0]).unwrap(),
        0.0
    );
    let mut rc = column_finish_model();
    rc.stories[1].fireproof = model.stories[1].fireproof;
    assert_eq!(
        crate::fireproof::primary_line_weight(&rc, &rc.elements[0]).unwrap(),
        0.0
    );
}

#[test]
fn fireproof_active_unresolved_inputs_are_errors() {
    use sepika_core::model::{FireproofKind, FrameSectionUse};
    let mut model = fireproof_model(
        SectionShape::SteelH {
            height: 400.0,
            width: 200.0,
            web_thick: 8.0,
            flange_thick: 13.0,
            root_r: Some(13.0),
        },
        FrameSectionUse::Column,
    );
    model.stories[1].fireproof.steel_kind = FireproofKind::Spray;
    model.stories[1].fireproof.steel_column_area_weight = 0.001;
    for case in 0..10 {
        let mut invalid = model.clone();
        match case {
            0 => invalid.sections[0].shape = None,
            1 => invalid.elements[0].section = None,
            2 => invalid.nodes[1].coord[2] = 9000.0,
            3 => {
                invalid.sections[0].shape = Some(SectionShape::SteelH {
                    root_r: None,
                    height: 400.0,
                    width: 200.0,
                    web_thick: 8.0,
                    flange_thick: 13.0,
                })
            }
            4 => {
                invalid.sections[0].shape = Some(SectionShape::SteelChannel {
                    height: 400.0,
                    width: 200.0,
                    web_thick: 8.0,
                    flange_thick: 13.0,
                })
            }
            5 => invalid.stories[1].fireproof.steel_column_area_weight = f64::NAN,
            6 => invalid.stories[1].fireproof.steel_column_area_weight = -0.001,
            7 => invalid.sections[0].material = None,
            8 => invalid.sections[0].frame_use = None,
            _ => invalid.nodes[1].coord[2] = f64::NAN,
        }
        assert!(
            enumerate_self_weight(&invalid, invalid.load_cfg.as_ref().unwrap()).is_err(),
            "case={case}"
        );
        assert!(generate_stories(&invalid, None).is_err(), "case={case}");
    }
    model.stories[1].fireproof.steel_kind = FireproofKind::None;
    model.sections[0].shape = None;
    model.sections[0].property_basis.area = sepika_core::model::PropertyBasis::Supplied;
    assert!(enumerate_self_weight(&model, model.load_cfg.as_ref().unwrap()).is_ok());
}

#[test]
fn fireproof_unresolved_structure_is_not_rc_exclusion() {
    use sepika_core::model::{FireproofKind, FrameSectionUse};
    {
        let shape = {
            SectionShape::SteelPipe {
                outer_dia: 400.0,
                thick: 12.0,
            }
        };
        let mut model = fireproof_model(shape, FrameSectionUse::Column);
        {
            model.stories[1].fireproof.steel_kind = FireproofKind::Spray;
            model.stories[1].fireproof.steel_column_area_weight = 0.001;
            model.sections[0].material = None;
        }
        model.sections[0].shape = None;
        assert!(enumerate_self_weight(&model, model.load_cfg.as_ref().unwrap()).is_err());
        assert!(generate_stories(&model, None).is_err());
    }
}

#[test]
fn rc柱仕上げは階共通値と実形状を使いdlと地震用重量で一致する() {
    use sepika_core::section_shape::{CircleColumnHoop, RcCircleColumnRebar, SectionShape};
    let rect = column_finish_model().sections[0].shape.clone().unwrap();
    let shapes = [
        (rect, 2400.0),
        (
            SectionShape::RcColumnCircle {
                d: 600.0,
                rebar: RcCircleColumnRebar {
                    main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
                    count: 0,
                    cover: 40.0,
                    hoop: CircleColumnHoop {
                        kind: sepika_core::section_shape::CircleColumnHoopKind::Other,
                        dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                        pitch: 100.0,
                    },
                },
            },
            std::f64::consts::PI * 600.0,
        ),
    ];
    for (shape, phi) in shapes {
        for (bottom, top) in [
            ([0.0, 0.0, 0.0], [0.0, 0.0, 3000.0]),
            ([0.0, 0.0, 0.0], [4000.0, 0.0, 3000.0]),
            ([0.0, 0.0, 3000.0], [4000.0, 0.0, 3000.0]),
            ([0.0, 0.0, 0.0], [0.0, 0.0, 6000.0]),
            ([0.0, 0.0, 0.0], [0.0, 0.0, 4500.0]),
        ] {
            let mut model = column_finish_model();
            model.nodes[0].coord = bottom;
            model.nodes[1].coord = top;
            if bottom[2] > 0.0 {
                let mut lowest = model.nodes[0].clone();
                lowest.id = NodeId(model.nodes.len() as u32);
                lowest.coord = [0.0, 0.0, 0.0];
                model.nodes.push(lowest);
            }
            model.sections[0].shape = Some(shape.clone());
            model.sections[0].width = 123.0;
            model.sections[0].depth = 456.0;
            let baseline = line_weights(&model)[0];
            model.stories[0].column_finish_area_weight = 0.009;
            model.stories[1].column_finish_area_weight = 0.001;
            model.stories[2].column_finish_area_weight = 0.002;
            model.load_cfg = Some(LoadCfg {
                finish_area_weight: vec![(ElemId(0), 1.0)],
                ..Default::default()
            });
            let q = if top[2] <= 3000.0 { 0.001 } else { 0.002 };
            let len = dist3(bottom, top);
            let expected = baseline + q * phi * len;
            assert!((line_weights(&model)[0] - expected).abs() < 1e-7);
            let (nodal, member) = crate::self_weight::self_weight_case_content(
                &model,
                model.load_cfg.as_ref().unwrap(),
            )
            .unwrap();
            let dl = nodal.iter().map(|l| -l.values[2]).sum::<f64>()
                + member
                    .iter()
                    .map(|l| match l.kind {
                        MemberLoadKind::Distributed { a, b, w1, w2 } => (b - a) * (w1 + w2) / 2.0,
                        MemberLoadKind::Point { p, .. } => p,
                    })
                    .sum::<f64>();
            assert!((dl - expected).abs() < 1e-7);
            let generated = generate_stories(&model, None).unwrap();
            let seismic: f64 = generated
                .stories
                .iter()
                .map(|s| s.seismic_weight.unwrap())
                .sum();
            assert!((seismic - expected).abs() < 1e-7);
            model.load_cases.push(LoadCase {
                origin: Default::default(),
                id: LoadCaseId(0),
                name: "DL".into(),
                kind: LoadCaseKind::Dead,
                nodal,
                member,
            });
            let synced = generate_stories_with_synced_self_weight(
                &model,
                &[LoadCaseId(0)],
                MassMethod::default(),
            )
            .unwrap();
            assert!(
                (synced
                    .stories
                    .iter()
                    .map(|s| s.seismic_weight.unwrap())
                    .sum::<f64>()
                    - expected)
                    .abs()
                    < 1e-7
            );
            model.elements[0].nodes.reverse();
            assert!((line_weights(&model)[0] - expected).abs() < 1e-7);
        }
    }
}

#[test]
fn 同一階の柱は個別仕上げを無視して共通値を適用し別階は別の値になる() {
    let mut model = column_finish_model();
    for (id, z) in [(2, 3000.0), (3, 6000.0)] {
        model.nodes.push(Node {
            id: NodeId(id),
            coord: [2000.0, 0.0, z],
            ..model.nodes[1].clone()
        });
    }
    model.elements.push(ElementData {
        id: ElemId(1),
        nodes: [NodeId(0), NodeId(2)].into_iter().collect(),
        ..model.elements[0].clone()
    });
    model.elements.push(ElementData {
        id: ElemId(2),
        nodes: [NodeId(2), NodeId(3)].into_iter().collect(),
        ..model.elements[0].clone()
    });
    let baseline = line_weights(&model);
    model.stories[1].column_finish_area_weight = 0.001;
    model.stories[2].column_finish_area_weight = 0.003;
    model.load_cfg = Some(LoadCfg {
        finish_area_weight: vec![(ElemId(0), 0.5), (ElemId(1), 0.9)],
        ..Default::default()
    });
    let weights = line_weights(&model);
    for i in 0..3 {
        let elem = &model.elements[i];
        let len = dist3(
            model.nodes[elem.nodes[0].index()].coord,
            model.nodes[elem.nodes[1].index()].coord,
        );
        let q = if i == 2 { 0.003 } else { 0.001 };
        assert!((weights[i] - baseline[i] - q * 2400.0 * len).abs() < 1e-7);
    }
}

#[test]
fn 階未解決と不正柱仕上げは重量を欠落させずエラーにする() {
    let mut model = column_finish_model();
    model.nodes[1].coord[2] = 6500.0;
    assert!(enumerate_self_weight(&model, &LoadCfg::default())
        .err()
        .unwrap()
        .contains("所属階"));
    model.nodes[1].coord[2] = 3000.0;
    for q in [-0.001, f64::NAN, f64::INFINITY] {
        model.stories[1].column_finish_area_weight = q;
        assert!(enumerate_self_weight(&model, &LoadCfg::default()).is_err());
    }
    model.stories[1].column_finish_area_weight = 0.001;
    model.sections[0].shape = None;
    assert!(enumerate_self_weight(&model, &LoadCfg::default()).is_err());
    model.stories.clear();
    assert!(enumerate_self_weight(&model, &LoadCfg::default()).is_err());
}

#[test]
fn 階共通柱仕上げはブレースとs柱に適用しない() {
    use sepika_core::model::FrameSectionUse;
    for case in 1..3 {
        let mut model = column_finish_model();
        match case {
            1 => {
                model.sections[0].shape = None;
                model.sections[0].frame_use = Some(FrameSectionUse::Brace);
                model.elements[0].kind = ElementKind::Brace
            }
            _ => {
                model.materials[0].category = MaterialCategory::Steel;
                model.materials[0].fc = None;
                model.sections[0].shape = Some(steel_h_shape());
            }
        }
        let baseline = line_weights(&model)[0];
        model.stories[1].column_finish_area_weight = 0.001;
        assert_eq!(line_weights(&model)[0], baseline);
        model.load_cfg = Some(LoadCfg {
            finish_area_weight: vec![(ElemId(0), 0.002)],
            extra_line_weight: vec![(ElemId(0), 1.5)],
            ..Default::default()
        });
        assert!(
            (line_weights(&model)[0] - baseline - (0.002 * 1200.0 + 1.5) * 3000.0).abs() < 1e-7
        );
    }
}

#[test]
fn test_finish_area_weight_beam_perimeter_three_side() {
    // 水平梁(非鉛直)。φ=b+2D の三面仕上げ。
    let mut model = Model {
        stories: explicit_stories(&[0.0, 3000.0]),
        ..Default::default()
    };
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
        coord: [0.0, 0.0, 3000.0],
        restraint: Dof6Mask::FREE,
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
    model.sections.push(Section {
        frame_use: Some(FrameSectionUse::Girder),
        id: SectionId(0),
        name: "Beam".into(),
        area: 90000.0,
        iy: 1.0e8,
        iz: 1.0e8,
        j: 1.0e8,
        depth: 600.0,
        width: 300.0,
        as_y: 8000.0,
        as_z: 8000.0,
        floor: None,
        panel_thickness: None,
        thickness: None,
        shape: None,
        material: Some(MaterialId(0)),
        rebar_material: None,
        shear_rebar_material: None,
        property_basis: Default::default(),
    });
    model.materials.push(Material {
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
        id: MaterialId(0),
        name: "S".into(),
        category: MaterialCategory::Steel,
        young: 205000.0,
        poisson: 0.3,
        density: 7.85e-9,
        shear: None,
        fc: None,
        fy: None,
    });
    model.elements.push(ElementData {
        id: ElemId(0),
        kind: ElementKind::Beam,
        nodes: [NodeId(1), NodeId(2)].into_iter().collect(),
        section: Some(SectionId(0)),
        local_axis: LocalAxis {
            ref_vector: [0.0, 0.0, 1.0],
        },
        end_cond: [EndCondition::Fixed, EndCondition::Fixed],
        force_regime: ForceRegime::default(),
        rigid_zone: RigidZone::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    });
    let wf = 0.0015;
    model.load_cfg = Some(LoadCfg {
        finish_area_weight: vec![(ElemId(0), wf)],
        ..Default::default()
    });
    let gen = generate_stories(&model, None).unwrap();
    let len = 6000.0;
    let phi = 300.0 + 2.0 * 600.0;
    // 両端(node1, node2)とも z=3000 の同一階に属するため、全量がその階に現れる。
    let expected = 78.5e-6 * 90000.0 * len + wf * phi * len;
    assert!(
        (gen.stories[1].seismic_weight.unwrap() - expected).abs() < 1e-6,
        "{}",
        gen.stories[1].seismic_weight.unwrap()
    );
}

#[test]
fn test_base_column_depth_addition_depends_on_lower_connection() {
    for (label, levels, nodes, sections, elements, base_story, top_story, extra_depth) in [
        (
            "下階接続なし",
            vec![0.0, 3000.0],
            vec![
                ([0.0, 0.0, 0.0], Dof6Mask::FIXED),
                ([0.0, 0.0, 3000.0], Dof6Mask::FREE),
                ([4000.0, 0.0, 0.0], Dof6Mask::FIXED),
            ],
            vec![("Col", 90000.0, 300.0, 300.0), ("Beam", 0.0, 600.0, 300.0)],
            vec![
                (ElementKind::Beam, vec![0, 1], 0, [1.0, 0.0, 0.0]),
                (ElementKind::Beam, vec![0, 2], 1, [0.0, 0.0, 1.0]),
            ],
            0,
            1,
            300.0,
        ),
        (
            "下階鉛直ブレース",
            vec![-3000.0, 0.0, 3000.0],
            vec![
                ([0.0, 0.0, 0.0], Dof6Mask::FIXED),
                ([0.0, 0.0, 3000.0], Dof6Mask::FREE),
                ([4000.0, 0.0, 0.0], Dof6Mask::FIXED),
                ([0.0, 0.0, -3000.0], Dof6Mask::FIXED),
            ],
            vec![
                ("Col", 90000.0, 300.0, 300.0),
                ("Beam", 0.0, 600.0, 300.0),
                ("Brace", 0.0, 200.0, 200.0),
            ],
            vec![
                (ElementKind::Beam, vec![0, 1], 0, [1.0, 0.0, 0.0]),
                (ElementKind::Beam, vec![0, 2], 1, [0.0, 0.0, 1.0]),
                (ElementKind::Brace, vec![0, 3], 2, [1.0, 0.0, 0.0]),
            ],
            1,
            2,
            300.0,
        ),
        (
            "下階3節点線材",
            vec![-3000.0, 0.0, 3000.0],
            vec![
                ([0.0, 0.0, 0.0], Dof6Mask::FIXED),
                ([0.0, 0.0, 3000.0], Dof6Mask::FREE),
                ([4000.0, 0.0, 0.0], Dof6Mask::FIXED),
                ([0.0, 0.0, -3000.0], Dof6Mask::FIXED),
                ([3000.0, 0.0, -3000.0], Dof6Mask::FIXED),
            ],
            vec![
                ("Col", 90000.0, 300.0, 300.0),
                ("Beam", 0.0, 600.0, 300.0),
                ("VBeam3", 0.0, 300.0, 300.0),
            ],
            vec![
                (ElementKind::Beam, vec![0, 1], 0, [1.0, 0.0, 0.0]),
                (ElementKind::Beam, vec![0, 2], 1, [0.0, 0.0, 1.0]),
                (ElementKind::Beam, vec![0, 3, 4], 2, [1.0, 0.0, 0.0]),
            ],
            1,
            2,
            300.0,
        ),
        (
            "下階2節点柱",
            vec![-3000.0, 0.0, 3000.0],
            vec![
                ([0.0, 0.0, -3000.0], Dof6Mask::FIXED),
                ([0.0, 0.0, 0.0], Dof6Mask::FREE),
                ([0.0, 0.0, 3000.0], Dof6Mask::FREE),
                ([4000.0, 0.0, 0.0], Dof6Mask::FIXED),
            ],
            vec![
                ("Col", 90000.0, 300.0, 300.0),
                ("ColLower", 0.0, 300.0, 300.0),
                ("Beam", 0.0, 600.0, 300.0),
            ],
            vec![
                (ElementKind::Beam, vec![0, 1], 1, [1.0, 0.0, 0.0]),
                (ElementKind::Beam, vec![1, 2], 0, [1.0, 0.0, 0.0]),
                (ElementKind::Beam, vec![1, 3], 2, [0.0, 0.0, 1.0]),
            ],
            1,
            2,
            0.0,
        ),
    ] {
        let mut model = Model {
            stories: explicit_stories(&levels),
            ..Default::default()
        };
        for (index, (coord, restraint)) in nodes.into_iter().enumerate() {
            model.nodes.push(Node {
                id: NodeId(index as u32),
                coord,
                restraint,
                mass: None,
                story: None,
                support_spring: None,
            });
        }
        for (index, (name, area, depth, width)) in sections.into_iter().enumerate() {
            let weightless = matches!(name, "ColLower" | "VBeam3");
            model.sections.push(Section {
                frame_use: Some(match name {
                    "Col" | "ColLower" | "VBeam3" => FrameSectionUse::Column,
                    "Brace" => FrameSectionUse::Brace,
                    _ => FrameSectionUse::Girder,
                }),
                id: SectionId(index as u32),
                name: name.into(),
                area,
                iy: 1.0e8,
                iz: 1.0e8,
                j: 1.0e8,
                depth,
                width,
                as_y: 8000.0,
                as_z: 8000.0,
                floor: None,
                panel_thickness: None,
                thickness: None,
                shape: match name {
                    "Col" => Some(rc_rect_shape_with_size(300.0)),
                    "ColLower" | "VBeam3" => Some(SectionShape::SteelFlatBar {
                        width,
                        thick: depth,
                    }),
                    _ => None,
                },
                material: Some(MaterialId(u32::from(weightless))),
                rebar_material: None,
                shear_rebar_material: None,
                property_basis: Default::default(),
            });
        }
        model.materials.push(Material {
            approved_rebar: Default::default(),
            strength_factor: None,
            concrete_class: Default::default(),
            id: MaterialId(0),
            name: "Fc24".into(),
            category: MaterialCategory::Concrete,
            young: 23000.0,
            poisson: 0.2,
            density: 2.4e-9,
            shear: None,
            fc: Some(24.0),
            fy: None,
        });
        model.materials.push(Material {
            id: MaterialId(1),
            name: "自重除外鋼材".into(),
            category: MaterialCategory::Steel,
            density: 0.0,
            fc: None,
            fy: Some(235.0),
            ..model.materials[0].clone()
        });
        for (index, (kind, nodes, section, ref_vector)) in elements.into_iter().enumerate() {
            model.elements.push(ElementData {
                id: ElemId(index as u32),
                kind,
                nodes: nodes.into_iter().map(NodeId).collect(),
                section: Some(SectionId(section)),
                local_axis: LocalAxis { ref_vector },
                end_cond: [EndCondition::Fixed, EndCondition::Fixed],
                force_regime: ForceRegime::default(),
                rigid_zone: RigidZone::default(),
                end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
                plastic_zone: None,
                spring: None,
            });
        }
        let generated = generate_stories(&model, None).unwrap();
        let w_col = 2.4e-9 * 90000.0 * 3000.0 * GRAVITY_MM_S2;
        let w_extra = 2.4e-9 * 90000.0 * extra_depth * GRAVITY_MM_S2;
        assert!(
            (generated.stories[top_story].seismic_weight.unwrap() - w_col / 2.0).abs() < 1e-6,
            "{label}: 柱頭"
        );
        assert!(
            (generated.stories[base_story].seismic_weight.unwrap() - (w_col / 2.0 + w_extra)).abs()
                < 1e-6,
            "{label}: 柱脚"
        );
    }
}

/// K型ブレース: 基準節点(node2, node3)から内部節点(node4)へ2本のブレースが
/// 集まる形。ブレース断面積を非対称にして配分規則による重心の違いを検出する。
fn k_brace_model(rule: KBraceWeightRule) -> Model {
    let mut model = Model {
        stories: explicit_stories(&[0.0, 3000.0]),
        ..Default::default()
    };
    let coords = [
        [0.0, 0.0, 0.0],
        [4000.0, 0.0, 0.0],
        [0.0, 0.0, 3000.0],
        [4000.0, 0.0, 3000.0],
        [2000.0, 0.0, 3000.0],
    ];
    for (i, c) in coords.iter().enumerate() {
        model.nodes.push(Node {
            id: NodeId(i as u32),
            coord: *c,
            restraint: if i < 2 {
                Dof6Mask::FIXED
            } else {
                Dof6Mask::FREE
            },
            mass: None,
            story: None,
            support_spring: None,
        });
    }
    // 柱(自重ゼロ、node2/node3 を「基準節点」化するために存在)
    model.sections.push(Section {
        frame_use: Some(FrameSectionUse::Column),
        id: SectionId(0),
        name: "Col".into(),
        area: 0.0,
        iy: 1.0e8,
        iz: 1.0e8,
        j: 1.0e8,
        depth: 300.0,
        width: 300.0,
        as_y: 8000.0,
        as_z: 8000.0,
        floor: None,
        panel_thickness: None,
        thickness: None,
        shape: None,
        material: Some(MaterialId(0)),
        rebar_material: None,
        shear_rebar_material: None,
        property_basis: Default::default(),
    });
    model.sections.push(Section {
        frame_use: Some(FrameSectionUse::Brace),
        id: SectionId(1),
        name: "Brace1".into(),
        area: 10000.0,
        iy: 1.0e6,
        iz: 1.0e6,
        j: 1.0e6,
        depth: 200.0,
        width: 200.0,
        as_y: 1000.0,
        as_z: 1000.0,
        floor: None,
        panel_thickness: None,
        thickness: None,
        shape: None,
        material: Some(MaterialId(0)),
        rebar_material: None,
        shear_rebar_material: None,
        property_basis: Default::default(),
    });
    model.sections.push(Section {
        frame_use: Some(FrameSectionUse::Brace),
        id: SectionId(2),
        name: "Brace2".into(),
        area: 20000.0,
        iy: 1.0e6,
        iz: 1.0e6,
        j: 1.0e6,
        depth: 200.0,
        width: 200.0,
        as_y: 1000.0,
        as_z: 1000.0,
        floor: None,
        panel_thickness: None,
        thickness: None,
        shape: None,
        material: Some(MaterialId(0)),
        rebar_material: None,
        shear_rebar_material: None,
        property_basis: Default::default(),
    });
    model.materials.push(Material {
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
        id: MaterialId(0),
        name: "S".into(),
        category: MaterialCategory::Steel,
        young: 205000.0,
        poisson: 0.3,
        density: 7.85e-9,
        shear: None,
        fc: None,
        fy: None,
    });
    let axis = LocalAxis {
        ref_vector: [0.0, 0.0, 1.0],
    };
    model.elements.push(ElementData {
        id: ElemId(0),
        kind: ElementKind::Beam,
        nodes: [NodeId(0), NodeId(2)].into_iter().collect(),
        section: Some(SectionId(0)),
        local_axis: axis,
        end_cond: [EndCondition::Fixed, EndCondition::Fixed],
        force_regime: ForceRegime::default(),
        rigid_zone: RigidZone::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    });
    model.elements.push(ElementData {
        id: ElemId(1),
        kind: ElementKind::Beam,
        nodes: [NodeId(1), NodeId(3)].into_iter().collect(),
        section: Some(SectionId(0)),
        local_axis: axis,
        end_cond: [EndCondition::Fixed, EndCondition::Fixed],
        force_regime: ForceRegime::default(),
        rigid_zone: RigidZone::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    });
    model.elements.push(ElementData {
        id: ElemId(2),
        kind: ElementKind::Brace,
        nodes: [NodeId(2), NodeId(4)].into_iter().collect(),
        section: Some(SectionId(1)),
        local_axis: axis,
        end_cond: [EndCondition::Fixed, EndCondition::Fixed],
        force_regime: ForceRegime::default(),
        rigid_zone: RigidZone::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    });
    model.elements.push(ElementData {
        id: ElemId(3),
        kind: ElementKind::Brace,
        nodes: [NodeId(3), NodeId(4)].into_iter().collect(),
        section: Some(SectionId(2)),
        local_axis: axis,
        end_cond: [EndCondition::Fixed, EndCondition::Fixed],
        force_regime: ForceRegime::default(),
        rigid_zone: RigidZone::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    });
    model.load_cfg = Some(LoadCfg {
        k_brace_rule: rule,
        ..Default::default()
    });
    model
}

#[test]
fn test_k_brace_rules_preserve_weight_and_expected_centroids() {
    let density = 7.85e-9;
    let len = 2000.0;
    let w1 = density * 10000.0 * len * GRAVITY_MM_S2;
    let w2 = density * 20000.0 * len * GRAVITY_MM_S2;
    let expected_internal = (1000.0 * w1 + 3000.0 * w2) / (w1 + w2);
    let expected_base = 4000.0 * w2 / (w1 + w2);
    let mut observed = Vec::new();
    for (rule, expected) in [
        (None, expected_internal),
        (Some(KBraceWeightRule::InternalNodes), expected_internal),
        (Some(KBraceWeightRule::BaseNodesOnly), expected_base),
    ] {
        let mut model = k_brace_model(KBraceWeightRule::InternalNodes);
        model.load_cfg = rule.map(|k_brace_rule| LoadCfg {
            k_brace_rule,
            ..Default::default()
        });
        let generated = generate_stories(&model, None).unwrap();
        let center = generated.rep_nodes[1].coord[0];
        assert!(
            (center - expected).abs() < 1e-2,
            "rule={rule:?} center={center}"
        );
        observed.push((center, generated.stories[1].seismic_weight.unwrap()));
    }
    assert!(observed[2].0 > observed[1].0);
    assert!((observed[1].1 - observed[2].1).abs() < 1e-6);
}

/// 断面形状と材料を階ごとに割り当てた [`two_story_model`]。
/// `lower`・`upper` はそれぞれ 1F・2F の柱梁に与える形状と材料の区分。
///
/// 階の構造種別は部材の構造種別から決まり、それは材料の区分で決まるため、
/// 形状だけでなく材料も階ごとに割り当てる。
fn two_story_model_with_shapes(
    lower: (sepika_core::section_shape::SectionShape, MaterialCategory),
    upper: (sepika_core::section_shape::SectionShape, MaterialCategory),
) -> Model {
    let mut model = two_story_model();
    model.sections = vec![
        lower.0.to_section(SectionId(0), "1F".into()),
        upper.0.to_section(SectionId(1), "2F".into()),
    ];
    model.materials[0].category = lower.1;
    let mut upper_mat = model.materials[0].clone();
    upper_mat.id = MaterialId(1);
    upper_mat.category = upper.1;
    model.materials.push(upper_mat);
    for mat in &mut model.materials {
        mat.fc = (mat.category == MaterialCategory::Concrete).then_some(24.0);
    }
    for e in &mut model.elements {
        let top_z = e
            .nodes
            .iter()
            .map(|n| model.nodes[n.index()].coord[2])
            .fold(f64::NEG_INFINITY, f64::max);
        let lower_story = top_z <= 3500.0;
        e.section = Some(if lower_story {
            SectionId(0)
        } else {
            SectionId(1)
        });
    }
    model.sections[0].material = Some(MaterialId(0));
    model.sections[1].material = Some(MaterialId(1));
    for i in 0..2 {
        model.sections[i].frame_use = Some(FrameSectionUse::Column);
        let mut girder = model.sections[i].clone();
        girder.id = SectionId((i + 2) as u32);
        girder.name.push_str("大梁");
        girder.frame_use = Some(FrameSectionUse::Girder);
        if girder.rc_frame_use() == Some(FrameSectionUse::Column) {
            girder.shape = None;
            girder.property_basis = Default::default();
        }
        model.sections.push(girder);
    }
    model.elements[4].section = Some(SectionId(2));
    model.elements[5].section = Some(SectionId(3));
    model
}

fn rc_rect_shape() -> sepika_core::section_shape::SectionShape {
    rc_rect_shape_with_size(600.0)
}

fn rc_rect_shape_with_size(size_mm: f64) -> SectionShape {
    use sepika_core::section_shape::{RcRectColumnRebar, RectColumnHoop};
    sepika_core::section_shape::SectionShape::RcColumnRect {
        b: size_mm,
        d: size_mm,
        rebar: RcRectColumnRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
            x: vec![4],
            y: vec![4],
            cover: 40.0,
            hoop: RectColumnHoop {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs_x: 2,
                legs_y: 2,
            },
        },
    }
}

fn rounded_column_model() -> Model {
    let mut model = fireproof_model(steel_h_shape(), FrameSectionUse::Column);
    model.nodes[1].coord = [0.0, 0.0, 3000.0];
    model.stories = explicit_stories(&[0.0, 3000.0]);
    model.load_cfg = None;
    model
}

fn steel_h_shape() -> sepika_core::section_shape::SectionShape {
    sepika_core::section_shape::SectionShape::SteelH {
        root_r: Some(0.0),
        height: 400.0,
        width: 200.0,
        web_thick: 8.0,
        flange_thick: 13.0,
    }
}

#[test]
fn test_generate_infers_story_structure_from_members() {
    use sepika_core::model::StoryStructure;
    let model = two_story_model_with_shapes(
        (rc_rect_shape(), MaterialCategory::Concrete),
        (steel_h_shape(), MaterialCategory::Steel),
    );
    let gen = generate_stories(&model, Some(LoadCaseId(0))).unwrap();
    assert_eq!(gen.stories.len(), 3, "基部の床を含めて 3 階");
    assert_eq!(gen.stories[1].structure, StoryStructure::Rc);
    assert_eq!(gen.stories[2].structure, StoryStructure::S);
}

#[test]
fn test_generate_story_structure_follows_material_not_shape() {
    use sepika_core::model::StoryStructure;
    let model = two_story_model_with_shapes(
        (steel_h_shape(), MaterialCategory::Concrete),
        (steel_h_shape(), MaterialCategory::Steel),
    );
    assert!(generate_stories(&model, Some(LoadCaseId(0))).is_err());
    let gen =
        generate_stories_with_opts(&model, &[LoadCaseId(0)], false, model.mass_method).unwrap();
    assert_eq!(gen.stories[1].structure, StoryStructure::Rc);
    assert_eq!(gen.stories[2].structure, StoryStructure::S);
}

#[test]
fn test_generate_story_structure_uses_material_without_shapes() {
    use sepika_core::model::StoryStructure;
    let model = two_story_model();
    let gen = generate_stories(&model, Some(LoadCaseId(0))).unwrap();
    assert!(gen.stories[1..]
        .iter()
        .all(|s| s.structure == StoryStructure::S));
}

#[test]
fn test_generate_story_rejects_missing_section_or_material() {
    for missing_section in [false, true] {
        let mut model = two_story_model();
        if missing_section {
            model.elements[0].section = None;
        } else {
            model.sections[0].material = None;
        }
        let error = generate_stories(&model, Some(LoadCaseId(0))).unwrap_err();
        assert!(
            error.contains("線材 0") && error.contains("断面"),
            "{error}"
        );
    }
}

#[test]
fn test_regeneration_keeps_user_defined_story_fields() {
    use sepika_core::model::{StandardFloorLoad, StoryLevelKind};
    let mut model = two_story_model();
    let gen = generate_stories(&model, Some(LoadCaseId(0))).unwrap();
    model.stories = gen.stories;
    model.stories[0].name = "1FL".into();
    model.stories[0].weight_override = Some(12345.0);
    model.stories[0].column_finish_area_weight = 0.002;
    model.stories[0].fireproof.steel_column_area_weight = 0.001;
    model.stories[0].fireproof.steel_beam_area_weight = 0.002;
    model.stories[0].seismic_weight = Some(12345.0);
    model.stories[0].standard_floor_load = Some(StandardFloorLoad {
        dead: 0.001,
        floor: 0.002,
        beam: 0.003,
        frame: 0.004,
        seismic: 0.005,
    });
    model.stories[1].name = "PH".into();
    model.stories[1].level_kind = StoryLevelKind::Penthouse { k: 0.7 };

    let fresh = generate_stories(&model, Some(LoadCaseId(0)))
        .unwrap()
        .stories;
    assert_eq!(fresh[0].name, "1FL", "階名を引き継ぐ");
    assert_eq!(fresh[0].weight_override, Some(12345.0));
    assert_eq!(
        fresh[0].seismic_weight,
        Some(12345.0),
        "手入力の重量が算定値へ優先する"
    );
    assert_eq!(fresh[1].name, "PH");
    assert_eq!(
        fresh[1].level_kind,
        StoryLevelKind::Penthouse { k: 0.7 },
        "階の種別も引き継ぐ"
    );
    assert_eq!(fresh[1].weight_override, None, "手入力のない階はそのまま");
    assert!(
        fresh[1].seismic_weight.unwrap() > 50000.0,
        "手入力のない階は自動算定値"
    );
    assert_eq!(fresh[0].standard_floor_load.unwrap().dead, 0.001);
    assert_eq!(fresh[0].column_finish_area_weight, 0.002);
    assert_eq!(fresh[0].fireproof, model.stories[0].fireproof);

    let mut with_inserted_floor = model.clone();
    with_inserted_floor.stories.insert(
        2,
        Story {
            wall_weights: Vec::new(),
            id: StoryId(2),
            name: "中間階".into(),
            elevation: Some(5250.0),
            ..model.stories[0].clone()
        },
    );
    for (i, story) in with_inserted_floor.stories.iter_mut().enumerate() {
        story.id = StoryId(i as u32);
    }
    for story in &mut with_inserted_floor.stories {
        story.node_ids.clear();
    }
    let regenerated = generate_stories(&with_inserted_floor, Some(LoadCaseId(0)))
        .unwrap()
        .stories;
    assert_eq!(
        regenerated
            .iter()
            .find(|s| s.elevation == Some(0.0))
            .unwrap()
            .column_finish_area_weight,
        0.002
    );
    assert_eq!(
        regenerated
            .iter()
            .find(|s| s.elevation == Some(0.0))
            .and_then(|s| s.standard_floor_load)
            .unwrap()
            .dead,
        0.001,
        "階の挿入後も標高で標準床荷重を引き継ぐ"
    );
}

/// 柱を中間高さで分割した 1 層モデル（各レベル 2 節点、中間に 2 節点）。
fn split_column_model() -> Model {
    let mut model = Model {
        stories: explicit_stories(&[0.0, 3500.0]),
        ..Default::default()
    };
    let coords = [
        [0.0, 0.0, 0.0],
        [6000.0, 0.0, 0.0],
        [0.0, 0.0, 1750.0],
        [6000.0, 0.0, 1750.0],
        [0.0, 0.0, 3500.0],
        [6000.0, 0.0, 3500.0],
    ];
    for (i, c) in coords.iter().enumerate() {
        model.nodes.push(Node {
            id: NodeId(i as u32),
            coord: *c,
            restraint: if i < 2 {
                Dof6Mask::FIXED
            } else {
                Dof6Mask::FREE
            },
            mass: None,
            story: None,
            support_spring: None,
        });
    }
    model
}

#[test]
fn test_mid_height_nodes_join_story_but_not_diaphragm() {
    let model = split_column_model();
    let gen = generate_stories(&model, None).unwrap();

    assert_eq!(gen.stories.len(), 2, "基部の床 + 上の床");
    assert_eq!(gen.stories[1].node_ids.len(), 4);
    assert_eq!(
        gen.node_story[0],
        Some(StoryId(0)),
        "基部は基部の床に属する"
    );
    assert_eq!(gen.node_story[2], Some(StoryId(1)), "中間節点も階に属する");
    assert_eq!(gen.node_story[4], Some(StoryId(1)));

    let slaves = gen_slaves(&gen, StoryId(1));
    assert_eq!(
        slaves,
        vec![NodeId(4), NodeId(5)],
        "スレーブは床面の節点だけ"
    );
}

#[test]
fn test_predefined_stories_drive_the_assignment() {
    let mut model = two_story_model();
    model.stories = explicit_stories(&[500.0, 7000.0]);
    model.stories[0].sl_offset_mm = Some(-500.0);
    model.stories[1].name = "RFL".into();
    let gen = generate_stories(&model, Some(LoadCaseId(0))).unwrap();
    assert_eq!(gen.stories.len(), 2);
    assert_eq!(gen.stories[0].fl_mm(), Some(500.0));
    assert_eq!(gen.stories[0].sl_mm(), Some(0.0));
    assert_eq!(gen.stories[1].name, "RFL");
    assert_eq!(gen.stories[1].node_ids.len(), 4);
    assert_eq!(gen_slaves(&gen, StoryId(1)).len(), 2);
}

#[test]
fn test_story_without_floor_nodes_gets_no_diaphragm() {
    let mut model = two_story_model();
    model.stories = explicit_stories(&[0.0, 3500.0, 10500.0]);
    model.stories[1].name = "3F".into();
    model.stories[2].name = "4F".into();

    let gen = generate_stories(&model, Some(LoadCaseId(0))).unwrap();
    assert_eq!(gen.stories.len(), 3, "定義した 2 階 + 補われた基部の床");
    assert_eq!(gen.stories[2].name, "4F");
    assert_eq!(
        gen.stories[2].node_ids.len(),
        2,
        "区間に入る節点（z=7000）は階に属する"
    );
    assert!(
        gen.stories[2].seismic_weight.unwrap() > 0.0,
        "その重量も階へ算入される"
    );
    assert_eq!(gen.constraints.len(), 2);
    assert!(gen_slaves(&gen, StoryId(2)).is_empty());
    assert_eq!(gen.rep_nodes.len(), 2, "剛床のない階には代表節点も作らない");
}

#[test]
fn explicit_lowest_fl_is_not_replaced_or_extended_from_structure_bottom() {
    let mut model = two_story_model();
    model.stories = explicit_stories(&[3500.0, 7000.0]);
    let result = generate_stories(&model, Some(LoadCaseId(0))).unwrap();
    assert_eq!(result.stories.len(), 2);
    assert_eq!(result.stories[0].fl_mm(), Some(3500.0));
    assert_eq!(result.node_story[0], Some(StoryId(0)));
    let mut generated = model.clone();
    generated.stories = result.stories;
    assert_eq!(generated.layers().len(), 1);
    assert_eq!(generated.layers()[0].height, 3500.0);
    model.stories[0].elevation = None;
    assert!(generate_stories(&model, None).unwrap_err().contains("FL"));
}

#[test]
fn one_cubic_metre_steel_keeps_independent_design_weight_and_physical_mass() {
    let mut model = two_story_model();
    model.elements.truncate(1);
    model.nodes.truncate(3);
    model.nodes[2].coord[2] = 1000.0;
    model.sections[0].area = 1e6;
    let generated = generate_stories(&model, None).unwrap();
    let design_total: f64 = generated
        .stories
        .iter()
        .filter_map(|s| s.seismic_weight)
        .sum();
    assert!((design_total - 78500.0).abs() < 1e-8);
    let physical = model.element_mass_properties(&model.elements[0]).unwrap();
    assert!((physical.mass_per_length * 1000.0 - 7.85).abs() < 1e-12);
    model.materials[0].density = 85e-6 / 9806.65;
    assert!(generate_stories(&model, None)
        .unwrap_err()
        .contains("過小評価"));
    assert!(
        (model
            .element_mass_properties(&model.elements[0])
            .unwrap()
            .mass_per_length
            * 1000.0
            - 8.66758781031239)
            .abs()
            < 1e-12
    );
}

#[test]
fn signed_static_reactions_keep_couple_and_existing_range_adapter() {
    for (a, b, w1, w2, ri, rj) in [
        (0.0, 6000.0, 1.0, -1.0, 1000.0, -1000.0),
        (1000.0, 4000.0, 1.0, -1.0, 250.0, -250.0),
        (0.0, 6000.0, 1.0, -1.0 + 1e-10, 1000.0000001, -999.9999998),
        (0.0, 6000.0, -1.0, 1.0, -1000.0, 1000.0),
        (2000.0, 5000.0, -1.0, 1.0, -250.0, 250.0),
        (0.0, 6000.0, 1.0, -0.9, 1100.0, -800.0),
        (-1000.0, 7000.0, 1.0, 1.0, 3000.0, 3000.0),
        (7000.0, 8000.0, 1.0, 1.0, 0.0, 0.0),
    ] {
        let actual = static_reactions(&MemberLoadKind::Distributed { a, b, w1, w2 }, 6000.0);
        assert!(
            (actual.0 - ri).abs() < 1e-8 && (actual.1 - rj).abs() < 1e-8,
            "{actual:?}"
        );
    }
    let tiny = static_reactions(
        &MemberLoadKind::Distributed {
            a: 0.0,
            b: 1e-10,
            w1: 1.0,
            w2: 1.0,
        },
        6000.0,
    );
    assert!(tiny.0 > 0.0 && tiny.1 > 0.0);
    let point = static_reactions(
        &MemberLoadKind::Point {
            a: 1500.0,
            p: 1000.0,
        },
        6000.0,
    );
    assert_eq!(point, (750.0, 250.0));
    assert_eq!(
        static_reactions(
            &MemberLoadKind::Point {
                a: 4500.0,
                p: 1000.0
            },
            6000.0
        ),
        (250.0, 750.0)
    );
    assert_eq!(
        static_reactions(
            &MemberLoadKind::Point {
                a: 1500.0,
                p: -1000.0
            },
            6000.0
        ),
        (-750.0, -250.0)
    );
    for len in [0.0, -1.0] {
        assert_eq!(
            static_reactions(&MemberLoadKind::Point { a: 10.0, p: 1000.0 }, len),
            (0.0, 0.0)
        );
    }
    for (a, expected) in [(-1.0, (1000.0, 0.0)), (7000.0, (0.0, 1000.0))] {
        assert_eq!(
            static_reactions(&MemberLoadKind::Point { a, p: 1000.0 }, 6000.0),
            expected
        );
    }
}

#[test]
fn signed_story_reactions_preserve_synced_negative_mass_diagnostic_and_direction_filter() {
    let mut model = two_story_model();
    model.elements.retain(|e| e.id == ElemId(4));
    model.materials[0].density = 0.;
    model.load_cases[0].nodal.clear();
    model.load_cases[0].member = vec![MemberLoad::manual(
        ElemId(4),
        [0.0, 0.0, -1.0],
        MemberLoadKind::Distributed {
            a: 0.0,
            b: 6000.0,
            w1: 1.0,
            w2: -1.0,
        },
    )];
    for method in [MassMethod::LumpedOnly, MassMethod::CorrectedLumped] {
        let err =
            generate_stories_with_synced_self_weight(&model, &[LoadCaseId(0)], method).unwrap_err();
        assert!(err.contains("節点 3 の質量相当重量が -1000"), "{err}");
    }
    for dir in [[1.0, 0.0, 0.0], [0.0, 0.0, 1.0]] {
        model.load_cases[0].member[0].dir = dir;
        assert!(generate_stories_with_synced_self_weight(
            &model,
            &[LoadCaseId(0)],
            MassMethod::LumpedOnly
        )
        .is_ok());
    }
}

#[test]
fn sl_assignment_and_diaphragms_preserve_explicit_input_and_exclude_off_plane_nodes() {
    let mut model = two_story_model();
    model.nodes.truncate(4);
    model.elements.truncate(2);
    model.load_cases.clear();
    model.stories = vec![
        Story::new(StoryId(0), "1F".into(), Some(3500.0), Some(-500.0)),
        Story::new(StoryId(1), "2F".into(), Some(7000.0), Some(-600.0)),
    ];
    for node in &mut model.nodes {
        node.coord[2] = if node.id.0 < 2 { 3000.0 } else { 6400.0 };
    }
    let mut intermediate = model.nodes[2].clone();
    intermediate.id = NodeId(4);
    intermediate.coord[2] = 5000.0;
    intermediate.story = Some(StoryId(0));
    model.nodes.push(intermediate);
    let manual = Constraint::rigid_diaphragm(StoryId(1), NodeId(2), vec![NodeId(3)]);
    model.constraints.push(manual.clone());
    let generated = generate_stories_with_opts(&model, &[], false, MassMethod::LumpedOnly).unwrap();
    assert_eq!(generated.stories.len(), 2);
    assert_eq!(generated.stories[0].fl_mm(), Some(3500.0));
    assert_eq!(generated.node_story[4], Some(StoryId(0)));
    assert!(generated.constraints.contains(&manual));
    assert!(generated.constraints.iter().all(|c| match c {
        Constraint::RigidDiaphragm { slaves, .. } => !slaves.contains(&NodeId(4)),
        _ => true,
    }));
    let mut supplied = model.clone();
    supplied.stories = generated.stories;
    assert_eq!(supplied.layers()[0].height, 3500.0);
    assert_eq!(supplied.layers()[0].structural_height_mm, 3400.0);
    model.stories[1].sl_offset_mm = None;
    assert!(generate_stories(&model, None).unwrap_err().contains("ΔSL"));
    model.stories.clear();
    assert!(generate_stories(&model, None).unwrap_err().contains("FL"));
    assert!(model.stories.is_empty());
}

#[test]
fn wall_weight_bands_reject_an_uncovered_edge_even_within_the_level_tolerance() {
    let model = wall_model();
    let weight = model.wall_weight(&model.wall_plates[0]).unwrap();
    let [low, high] = weight.z_range_mm;
    assert!(weight.story_bands(&[low, high]).is_ok());
    assert!(weight.story_bands(&[low + 0.001, high]).is_err());
    assert!(weight.story_bands(&[low, high - 0.001]).is_err());
}

#[test]
fn saved_wall_geometry_reports_missing_levels_without_dropping_band_boundaries() {
    let mut model = wall_model();
    model.stories = explicit_stories(&[0.0, 3000.0, 6000.0]);
    let generated = generate_stories(&model, None).unwrap();
    model.stories = generated.stories;
    model.wall_weight_generation = Some(sepika_core::model::WallWeightGenerationMode::Geometry);
    model.validate_wall_weight_generation().unwrap();
    let baseline = model.clone();
    for story in &mut model.stories {
        story.sl_offset_mm = None;
    }
    assert!(model
        .validate_wall_weight_generation()
        .unwrap_err()
        .contains("ΔSL"));
    model = baseline.clone();
    model.stories[1].sl_offset_mm = None;
    assert!(model
        .validate_wall_weight_generation()
        .unwrap_err()
        .contains("ΔSL"));
    model = baseline;
    model.stories[1].elevation = None;
    assert!(model
        .validate_wall_weight_generation()
        .unwrap_err()
        .contains("FL"));
}

#[test]
fn xyz_brace_self_weight_and_k_rule_use_physical_length_and_original_connections() {
    for (rule, center) in [
        (KBraceWeightRule::InternalNodes, 1800.0),
        (KBraceWeightRule::BaseNodesOnly, 1600.0),
    ] {
        let mut model = k_brace_model(rule);
        for element in &mut model.elements[2..] {
            element.end_offsets_mm = [[0.0; 3], [1000.0, 0.0, 0.0]];
        }
        let nodes = model.nodes.clone();
        let connections = model
            .elements
            .iter()
            .map(|e| e.nodes.clone())
            .collect::<Vec<_>>();
        let generated = generate_stories(&model, None).unwrap();
        approx::assert_relative_eq!(
            generated.stories[1].seismic_weight.unwrap(),
            3925.0,
            epsilon = 1e-8
        );
        approx::assert_relative_eq!(generated.rep_nodes[1].coord[0], center, epsilon = 1e-8);
        let cfg = model.load_cfg.as_ref().unwrap();
        let (nodal, member) = crate::self_weight::self_weight_case_content(&model, cfg).unwrap();
        let brace_loads = member.iter().filter(|l| l.elem.0 >= 2).collect::<Vec<_>>();
        assert_eq!(brace_loads.len(), 2);
        let mut total = 0.0;
        for (load, length) in brace_loads.into_iter().zip([3000.0, 1000.0]) {
            match load.kind {
                MemberLoadKind::Distributed { a, b, w1, w2 } => {
                    assert_eq!(a, 0.0);
                    assert_eq!(b, length);
                    total += (b - a) * (w1 + w2) / 2.0;
                }
                _ => panic!("自重は実軸全長の分布荷重"),
            }
        }
        approx::assert_relative_eq!(total, 3925.0, epsilon = 1e-8);
        assert!(nodal.iter().all(|load| load.values[2] == 0.0));
        assert_eq!(model.nodes, nodes);
        assert_eq!(
            model
                .elements
                .iter()
                .map(|e| e.nodes.clone())
                .collect::<Vec<_>>(),
            connections
        );
    }
}

#[test]
fn 鋼柱一立米の上下階負担を質量方式や直接指定にかかわらず一度だけ記録する() {
    let mut model = single_beam_model(4000., 7.85e-9, 250000., None, RigidZone::default(), None);
    model.stories[1].weight_override = Some(100_000.);
    let (mut nodal, member) =
        crate::self_weight::self_weight_case_content(&model, &LoadCfg::default()).unwrap();
    nodal.push(NodalLoad::manual(NodeId(1), [0., 0., -9806.65, 0., 0., 0.]));
    model.load_cases = vec![LoadCase {
        origin: Default::default(),
        kind: LoadCaseKind::Dead,
        id: LoadCaseId(0),
        name: sepika_core::model::DL_CASE_NAME.into(),
        nodal,
        member,
    }];
    for method in [MassMethod::CorrectedLumped, MassMethod::LumpedOnly] {
        for mode in [SelfWeightMode::Density, SelfWeightMode::SyncedGravityCases] {
            let synced = mode == SelfWeightMode::SyncedGravityCases;
            let cases: &[LoadCaseId] = if synced {
                &[LoadCaseId(0), LoadCaseId(0)]
            } else {
                &[]
            };
            let (generated, rows) =
                generate_stories_with_record(&model, cases, mode, method, true).unwrap();
            assert_eq!(
                generated,
                generate_stories_with_record(&model, cases, mode, method, false)
                    .unwrap()
                    .0
            );
            assert_eq!(rows.len(), 2);
            for (i, row) in rows.iter().enumerate() {
                let added = synced && i == 1;
                let (source, pair) = row.entries[0];
                assert_eq!(source, WeightSource::Member(ElemId(0)));
                assert!((pair.design_n - 39250.).abs() < 1e-7);
                assert!((pair.mass_t() - 3.925).abs() < 1e-10);
                assert!((row.automatic.mass_t() - if added { 4.925 } else { 3.925 }).abs() < 1e-10);
                assert!(
                    (row.automatic.design_n - if added { 49056.65 } else { 39250. }).abs() < 1e-7
                );
                if added {
                    assert!(row.entries.iter().any(|(key, w)| matches!(
                        key,
                        WeightSource::Gravity {
                            manual: true,
                            receiver: WeightReceiver::Node(NodeId(1)),
                            ..
                        }
                    ) && w.design_n == 9806.65
                        && w.physical_n == 9806.65));
                }
            }
            assert_eq!(rows[1].override_n, Some(100000.));
        }
    }
}
