//! 要素にならない壁版の自重分配のテスト。

use super::*;
use sepika_core::ids::{ElemId, MaterialId, NodeId, SectionId, WallPlateId, WallRegionId};
use sepika_core::model::{
    ElementData, ElementKind, EndCondition, ForceRegime, FrameSectionUse, LocalAxis, Material,
    MaterialCategory, Node, SecondaryMember, SecondaryMemberKind, WallPlate, WallRegion,
};

const T: f64 = 150.0;
const RHO: f64 = 2.4e-9;

fn node(id: u32, x: f64, z: f64) -> Node {
    Node {
        id: NodeId(id),
        coord: [x, 0.0, z],
        restraint: Default::default(),
        mass: None,
        story: None,
        support_spring: None,
    }
}

fn beam(id: u32, a: u32, b: u32) -> ElementData {
    ElementData {
        id: ElemId(id),
        kind: ElementKind::Beam,
        nodes: [NodeId(a), NodeId(b)].into_iter().collect(),
        section: Some(SectionId(1)),
        local_axis: LocalAxis {
            ref_vector: [0.0, 0.0, 1.0],
        },
        end_cond: [EndCondition::Fixed, EndCondition::Fixed],
        force_regime: ForceRegime::default(),
        rigid_zone: Default::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    }
}

fn plate(id: u32) -> WallPlate {
    WallPlate {
        opening_height_uses_beam_tops: false,
        dl_support: None,
        self_weight_shares: Vec::new(),
        id: WallPlateId(id),
        section: Some(SectionId(0)),
        opening_weight: 0.0,
        openings: Vec::new(),
        loads: vec![],
        slit: Default::default(),
    }
}

/// 4 節点境界の囲まれた壁版を、境界支持部材と明示負担率を伴って追加する。
fn add_plate(m: &mut Model, id: u32, boundary: [u32; 4], shares: [f64; 4]) {
    let nodes: Vec<NodeId> = boundary.into_iter().map(NodeId).collect();
    let mut p = plate(id);
    p.self_weight_shares = shares.to_vec();
    m.add_enclosed_wall_plate_from_nodes(&nodes, p);
}

/// 4m×3m の 1 構面。左右に柱、上下に大梁、中央 x=2000 に間柱 1 本。
fn bay() -> Model {
    let mut m = Model::default();
    for (id, x, z) in [
        (0, 0.0, 0.0),
        (1, 4000.0, 0.0),
        (2, 4000.0, 3000.0),
        (3, 0.0, 3000.0),
        (4, 2000.0, 0.0),
        (5, 2000.0, 3000.0),
    ] {
        m.nodes.push(node(id, x, z));
    }
    m.elements = vec![beam(0, 0, 3), beam(1, 1, 2), beam(2, 0, 1), beam(3, 3, 2)];
    let mut wall_sec = sepika_core::section_shape::SectionShape::RcWall {
        thickness: T,
        bars: {
            use sepika_core::section_shape::{StandardRebar, WallBar, WallBars};
            WallBars::both(WallBar::single(StandardRebar::D10, 71.33 / (T * 0.0025)))
        },
    }
    .to_section(SectionId(0), "W150".into());
    wall_sec.frame_use = Some(sepika_core::model::FrameSectionUse::Wall);
    wall_sec.material = Some(MaterialId(0));
    let mut beam_sec = wall_sec.clone();
    beam_sec.id = SectionId(1);
    beam_sec.name = "G".into();
    beam_sec.frame_use = Some(FrameSectionUse::Girder);
    beam_sec.area = 0.0;
    beam_sec.shape = None;
    beam_sec.property_basis.area = sepika_core::model::PropertyBasis::Supplied;
    beam_sec.thickness = None;
    beam_sec.width = 0.0;
    beam_sec.depth = 0.0;
    let mut col = beam_sec.clone();
    col.id = SectionId(2);
    col.name = "C".into();
    col.frame_use = Some(FrameSectionUse::Column);
    m.elements[0].section = Some(col.id);
    m.elements[1].section = Some(col.id);
    m.sections = vec![wall_sec, beam_sec, col];
    m.materials = vec![Material {
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
        id: MaterialId(0),
        name: "Fc24".into(),
        category: MaterialCategory::Concrete,
        young: 22000.0,
        poisson: 0.2,
        density: RHO,
        shear: None,
        fc: Some(24.0),
        fy: None,
    }];
    m
}

/// 壁全体（4000×3000×150）の自重 [N]。
fn full_weight() -> f64 {
    4000.0 * 3000.0 * T * RHO * sepika_core::units::GRAVITY_MM_S2
}

/// 間柱で 2 枚に分割された壁領域を作る。
fn split_by_post() -> Model {
    let mut m = bay();
    let mut post = m.sections[2].clone();
    post.id = SectionId(3);
    post.name = "P".into();
    post.frame_use = Some(FrameSectionUse::Post);
    m.sections.push(post);
    m.unassigned_posts.push(SecondaryMember {
        display_local_axis: None,
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        gravity_end_shares: Some([0.5, 0.5]),
        post_distances: None,
        lateral_bracing_exclusions: None,
        id: sepika_core::ids::SecondaryMemberId(0),
        kind: SecondaryMemberKind::Post,
        ends: sepika_core::model::SecondaryMemberEnds::Supported([
            sepika_core::model::SecondaryMemberAnchor {
                support: sepika_core::model::SupportMemberId::Primary(ElemId(2)),
                position: 0.5,
            },
            sepika_core::model::SecondaryMemberAnchor {
                support: sepika_core::model::SupportMemberId::Primary(ElemId(3)),
                position: 0.5,
            },
        ]),
        section: Some(SectionId(3)),
        name: "P1".into(),
    });
    m.rebuild_wall_assignment_regions();
    m.assign_enclosed_wall_plate_to_matching_region(
        &[NodeId(0), NodeId(4), NodeId(5), NodeId(3)],
        plate(0),
    )
    .expect("下流側の割当領域");
    m.assign_enclosed_wall_plate_to_matching_region(
        &[NodeId(4), NodeId(1), NodeId(2), NodeId(5)],
        plate(1),
    )
    .expect("上流側の割当領域");
    for p in &mut m.wall_plates {
        p.self_weight_shares = if p.id.0 == 0 {
            vec![0.0, 0.5, 0.0, 0.5]
        } else {
            vec![0.5, 0.0, 0.5, 0.0]
        };
    }
    let post = m.unassigned_posts.pop().expect("間柱");
    m.wall_regions = vec![WallRegion {
        id: WallRegionId(0),
        name: String::new(),
        boundary: vec![NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
        wall_plate_ids: vec![WallPlateId(0), WallPlateId(1)],
        posts: vec![post],
    }];
    m
}

#[test]
fn missing_clear_width_support_blocks_the_post_that_needs_the_wall_load() {
    let mut model = split_by_post();
    let post = SecondaryMemberId(0);
    assert!(crate::cascade::solve_for_design(&model, |_| 0., true)
        .unwrap()
        .members[&post]
        .member_loads
        .iter()
        .any(|load| matches!(load, MemberLoadKind::Distributed { w1, .. } if *w1 > 0.)));

    for reference in ["断面", "材料"] {
        if reference == "断面" {
            model.elements[0].section = None;
        } else {
            model.elements[0].section = Some(SectionId(2));
            model.sections[2].material = None;
        }
        let strict = distribute_enclosed_wall_plates(&model).unwrap_err();
        assert!(
            strict.contains("壁版 0") && strict.contains(&format!("周辺支持材の{reference}")),
            "{strict}"
        );
        let local = crate::cascade::solve_for_design(&model, |_| 0., true).unwrap();
        assert!(local.member_support_error(post).unwrap().contains("壁版 0"));
        assert!(!local.members.contains_key(&post));
    }

    model.sections[2].material = Some(MaterialId(0));
    model.wall_plates[0].opening_weight = f64::NAN;
    assert!(matches!(
        crate::cascade::solve_for_design(&model, |_| 0., true),
        Err(FloorDistributionError::SelfWeight(reason)) if reason.contains("開口部重量")
    ));
}

#[test]
fn 分割壁は単独の接続柱へ全量を渡し複数辺の場合は負担率を検証する() {
    use sepika_core::model::{WallAlignment, WallLayout};
    let mut model = bay();
    model.materials[0].density = 24e-6 / sepika_core::units::GRAVITY_MM_S2;
    add_plate(&mut model, 0, [0, 1, 2, 3], [1., 0., 0., 0.]);
    let mut row = WallLayout::new(WallPlateId(0));
    row.alignment = WallAlignment::Offset(-125.);
    row.rectangles_mm = vec![[0., 500., 1000., 2500.], [3000., 2000., 4000., 3000.]];
    model.put_wall_layout(row);
    assert!(dl_ratios(&model, &model.wall_plates[0])
        .unwrap_err()
        .contains("矛盾"));
    model.wall_plates[0].self_weight_shares = vec![0., 0.25, 0.75, 0.];
    let loads = distribute_enclosed_wall_plates(&model).unwrap();
    assert_eq!(loads.primary.len(), 3);
    for (id, weight_n, lo, hi) in [
        (0, 7200., 1. / 6., 5. / 6.),
        (1, 900., 2. / 3., 1.),
        (3, 2700., 0.75, 1.),
    ] {
        let beam = loads.primary.iter().find(|l| l.elem == ElemId(id)).unwrap();
        assert_eq!(beam.wall_arm_mm, [0., -125., 0.]);
        assert!((beam.cmq.q_i + beam.cmq.q_j - weight_n).abs() < 0.01);
        let LoadTarget::Span { t, .. } = beam.target else {
            panic!()
        };
        assert!((t[0] - lo).abs() < 1e-6 && (t[1] - hi).abs() < 1e-6);
    }
    let weight = model.wall_weight(&model.wall_plates[0]).unwrap();
    assert_eq!(weight.totals.matrix_n, 0.);
    assert!((weight.totals.design_n - 10800.).abs() < 0.01);
    let band = weight.story_band(-1., 3001.).unwrap();
    assert!((band.center_xy_mm[0] - 1500.).abs() < 1e-3);
    assert!((band.center_xy_mm[1] + 125.).abs() < 1e-6);
}

#[test]
fn 領域を覆う壁版も明示dl支持へ一度だけ分配する() {
    let mut m = bay();
    add_plate(&mut m, 0, [0, 1, 2, 3], [1.0, 0.0, 0.0, 0.0]);
    m.wall_regions = vec![WallRegion {
        id: WallRegionId(0),
        name: String::new(),
        boundary: vec![NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
        wall_plate_ids: vec![WallPlateId(0)],
        posts: Vec::new(),
    }];
    assert!(m.wall_plate_covers_region(&m.wall_plates[0]));
    let out = distribute_enclosed_wall_plates(&m).unwrap();
    assert!(out.posts.is_empty());
    assert_eq!(out.primary.len(), 1);
    assert!((out.primary[0].cmq.q_i + out.primary[0].cmq.q_j - full_weight()).abs() < 1e-6);
}

#[test]
fn 領域を覆っても断面が無ければ分配の対象になる() {
    use sepika_core::model::AreaLoad;

    let mut m = bay();
    add_plate(&mut m, 0, [0, 1, 2, 3], [1.0, 0.0, 0.0, 0.0]);
    m.wall_plates[0].section = None;
    m.wall_plates[0].loads = vec![AreaLoad {
        kind: "増打ち".into(),
        value: 1.0e-3,
    }];
    m.wall_regions = vec![WallRegion {
        id: WallRegionId(0),
        name: String::new(),
        boundary: vec![NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
        wall_plate_ids: vec![WallPlateId(0)],
        posts: Vec::new(),
    }];
    assert!(m.wall_plate_covers_region(&m.wall_plates[0]));
    assert!(!m.wall_plate_becomes_element(&m.wall_plates[0]));

    let out = distribute_enclosed_wall_plates(&m).unwrap();
    let primary_total: f64 = out
        .primary
        .iter()
        .map(|bl| match bl.shape {
            LoadShape::Uniform { w } => w * edge_len(&m, bl),
            _ => panic!("鉛直辺は等分布"),
        })
        .sum();
    let post_total: f64 = out
        .posts
        .values()
        .flat_map(|p| p.member_loads.iter())
        .map(|l| match *l {
            MemberLoadKind::Distributed { a, b, w1, w2 } => (w1 + w2) / 2.0 * (b - a),
            MemberLoadKind::Point { p, .. } => p,
        })
        .sum();
    let total = primary_total + post_total;
    let expected = m
        .wall_plate_self_weight(&m.wall_plates[0], &m)
        .expect("仕上げ分の自重が求まる");
    assert!(expected > 0.0, "仕上げ分の自重が 0 になっている");
    assert!(
        (total - expected).abs() / expected < 1e-9,
        "分配の総和={total} expected={expected}"
    );
}

#[test]
fn 間柱で分割された壁は左右の鉛直辺へ半分ずつ配る() {
    let m = split_by_post();
    assert!(wall_plates_without_load_path(&m).is_empty());
    let out = distribute_enclosed_wall_plates(&m).unwrap();

    let post = out
        .posts
        .get(&sepika_core::ids::SecondaryMemberId(0))
        .expect("間柱が荷重を受ける");
    let post_total: f64 = post
        .member_loads
        .iter()
        .map(|l| match *l {
            MemberLoadKind::Distributed { a, b, w1, w2 } => (w1 + w2) / 2.0 * (b - a),
            MemberLoadKind::Point { p, .. } => p,
        })
        .sum();
    assert!(
        (post_total - full_weight() / 2.0).abs() / full_weight() < 1e-9,
        "間柱は壁全体の 1/2 を受ける: {post_total}"
    );

    let primary_total: f64 = out
        .primary
        .iter()
        .map(|bl| match bl.shape {
            LoadShape::Uniform { w } => w * edge_len(&m, bl),
            _ => panic!("鉛直辺は等分布"),
        })
        .sum();
    assert!(
        (primary_total - full_weight() / 2.0).abs() / full_weight() < 1e-9,
        "左右の柱は合わせて壁全体の 1/2 を受ける: {primary_total}"
    );
    assert!(
        (post_total + primary_total - full_weight()).abs() / full_weight() < 1e-9,
        "総和保存"
    );
}

#[test]
fn 指定した辺がスリットで切れていれば別の辺へ振り替えない() {
    let mut m = split_by_post();
    let faces = m.wall_plates[0].column_face_nodes(&m).expect("下辺 2 節点");
    let k = usize::from(faces[0] != NodeId(0));
    m.wall_plates[0].slit.column_face[k] = true;

    assert_eq!(wall_plates_without_load_path(&m), vec![WallPlateId(0)]);
    assert!(edge_shares_with(
        &m,
        &m.wall_plates[0],
        crate::cascade::SelfWeightBasis::Design
    )
    .is_err());
}

#[test]
fn 梁際スリットで切れた辺に負担率を指定すると振り替えない() {
    let mut m = bay();
    add_plate(&mut m, 0, [0, 1, 2, 3], [1.0, 0.0, 0.0, 0.0]);
    m.wall_plates[0].slit.beam_face = [true, false];

    assert_eq!(wall_plates_without_load_path(&m), vec![WallPlateId(0)]);
    assert!(edge_shares_with(
        &m,
        &m.wall_plates[0],
        crate::cascade::SelfWeightBasis::Design
    )
    .is_err());
}

#[test]
fn 指定した辺の負担率どおりに壁自重を配る() {
    let mut m = bay();
    add_plate(&mut m, 0, [0, 1, 2, 3], [0.75, 0.0, 0.25, 0.0]);
    let out = edge_shares_with(
        &m,
        &m.wall_plates[0],
        crate::cascade::SelfWeightBasis::Design,
    )
    .unwrap();
    assert_eq!(out.len(), 2);
    assert_eq!(out[0].support, SupportMemberId::Primary(ElemId(2)));
    assert_eq!(out[1].support, SupportMemberId::Primary(ElemId(3)));
    assert!((out[0].total - full_weight() * 0.75).abs() < 1e-6);
    assert!((out[1].total - full_weight() * 0.25).abs() < 1e-6);
}

#[test]
fn 負担率を明示した壁版は梁際スリットで切れていない上下の梁へ自重を配る() {
    for (shares, beam_face, support) in [
        ([0.0, 0.0, 1.0, 0.0], [true, false], ElemId(3)),
        ([1.0, 0.0, 0.0, 0.0], [false, true], ElemId(2)),
    ] {
        let mut m = bay();
        add_plate(&mut m, 0, [0, 1, 2, 3], shares);
        m.wall_plates[0].slit.beam_face = beam_face;
        let out = edge_shares_with(
            &m,
            &m.wall_plates[0],
            crate::cascade::SelfWeightBasis::Design,
        )
        .unwrap();
        assert_eq!(out.len(), 1);
        assert_eq!(out[0].support, SupportMemberId::Primary(support));
        assert!(out[0].post().is_none());
        assert!((out[0].total - full_weight()).abs() / full_weight() < 1e-9);
    }
}

#[test]
fn 未指定や不正な負担率は配らず診断する() {
    for shares in [
        vec![],
        vec![1.0],
        vec![0.0; 4],
        vec![0.4, 0.0, 0.4, 0.0],
        vec![1.1, 0.0, -0.1, 0.0],
        vec![f64::NAN, 0.0, 0.0, 0.0],
        vec![f64::INFINITY, 0.0, 0.0, 0.0],
    ] {
        let mut m = split_by_post();
        m.wall_plates[0].self_weight_shares = shares;
        assert_eq!(wall_plates_without_load_path(&m), vec![WallPlateId(0)]);
        assert!(edge_shares_with(
            &m,
            &m.wall_plates[0],
            crate::cascade::SelfWeightBasis::Design
        )
        .is_err());
    }
}

#[test]
fn 支持区間が重複しても割当領域の支持部材へ配る() {
    let mut m = bay();
    add_plate(&mut m, 0, [0, 1, 2, 3], [1.0, 0.0, 0.0, 0.0]);

    m.elements.push(beam(4, 0, 4));
    m.rebuild_wall_assignment_regions();

    assert_eq!(m.wall_assignment_regions.regions.len(), 1, "1 面のまま");
    let boundary = &m.wall_assignment_regions.regions[0].boundary;
    assert_eq!(
        boundary
            .iter()
            .filter(|edge| edge.support == SupportMemberId::Primary(ElemId(2)))
            .count(),
        1,
        "重複コリニアの下辺は要素順で先の大梁 1 本が残る: {boundary:?}"
    );
    assert!(
        !boundary
            .iter()
            .any(|edge| edge.support == SupportMemberId::Primary(ElemId(4))),
        "半分だけ覆う大梁は境界に残らない: {boundary:?}"
    );

    assert!(wall_plates_without_load_path(&m).is_empty());
    let out = edge_shares_with(
        &m,
        &m.wall_plates[0],
        crate::cascade::SelfWeightBasis::Design,
    )
    .unwrap();
    assert_eq!(out.len(), 1);
    assert_eq!(
        out[0].support,
        SupportMemberId::Primary(ElemId(2)),
        "重複する大梁ではなく割当領域の支持部材へ配る"
    );
    assert!(
        (out[0].total - full_weight()).abs() / full_weight() < 1e-9,
        "全量を配る: {}",
        out[0].total
    );
}

fn edge_len(model: &Model, bl: &BeamLoad) -> f64 {
    let LoadTarget::Span { nodes, .. } = bl.target else {
        panic!("Span 以外は出さない");
    };
    let a = model.nodes[nodes[0].index()].coord;
    let b = model.nodes[nodes[1].index()].coord;
    let d = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt()
}

#[test]
fn dl支持反力は総和を保存する() {
    let m = split_by_post();
    let mut node_weight = vec![0.0; m.nodes.len()];
    accumulate_wall_and_secondary_dl_weight(&m, &mut node_weight).unwrap();

    let sum: f64 = node_weight.iter().sum();
    assert!(
        (sum - full_weight()).abs() / full_weight() < 1e-9,
        "総和保存: {sum}"
    );
    // 左右の壁版がそれぞれ半分を間柱へ伝えるため、間柱の各端は全重量の1/4、四隅は各1/8。
    for n in [4, 5] {
        assert!(
            (node_weight[n] - full_weight() / 4.0).abs() / full_weight() < 1e-9,
            "間柱端 {n}: {}",
            node_weight[n]
        );
    }
    for n in [0, 1, 2, 3] {
        assert!(
            (node_weight[n] - full_weight() / 8.0).abs() / full_weight() < 1e-9,
            "柱側 {n}: {}",
            node_weight[n]
        );
    }
}

#[test]
fn slit_at_loaded_girder_does_not_block_post_loaded_by_other_wall() {
    let mut model = split_by_post();
    model.wall_plates[0].dl_support = Some(sepika_core::model::WallDlSupport::LowerBeam);
    model.wall_plates[0].self_weight_shares.clear();
    let post = SecondaryMemberId(0);
    let before = crate::cascade::solve(&model, |_| 0.0, true).unwrap();
    assert!(before.members[&post].reactions[0] > 0.0);

    model.wall_plates[0].slit.beam_face[0] = true;
    assert!(crate::cascade::solve(&model, |_| 0.0, true).is_err());
    let partial = crate::cascade::solve_for_design(&model, |_| 0.0, true).unwrap();
    assert!(partial.support_errors()[0].contains("スリット"));
    assert!(!partial.has_incomplete_dependency(post));
    assert_eq!(
        partial.members[&post].reactions,
        before.members[&post].reactions
    );
}

#[test]
fn 柱に並走する間柱は柱の荷重を奪わない() {
    let mut m = split_by_post();
    m.wall_regions[0].posts.push(SecondaryMember {
        display_local_axis: None,
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        gravity_end_shares: None,
        post_distances: None,
        lateral_bracing_exclusions: None,
        id: sepika_core::ids::SecondaryMemberId(1),
        kind: SecondaryMemberKind::Post,
        ends: sepika_core::model::SecondaryMemberEnds::Supported([
            sepika_core::model::SecondaryMemberAnchor {
                support: SupportMemberId::Primary(ElemId(0)),
                position: 0.0,
            },
            sepika_core::model::SecondaryMemberAnchor {
                support: SupportMemberId::Primary(ElemId(0)),
                position: 1.0,
            },
        ]),
        section: Some(SectionId(1)),
        name: "P0".into(),
    });
    m.rebuild_wall_assignment_regions();

    let boundaries: Vec<_> = m
        .wall_assignment_regions
        .regions
        .iter()
        .map(|region| region.boundary.as_slice())
        .collect();
    assert!(
        boundaries.iter().any(|boundary| boundary
            .iter()
            .any(|edge| edge.support == SupportMemberId::Primary(ElemId(0)))),
        "柱側の鉛直辺は主架構が受け続ける: {boundaries:?}"
    );
    assert!(
        !boundaries.iter().any(|boundary| boundary
            .iter()
            .any(|edge| { edge.support == SupportMemberId::Secondary(SecondaryMemberId(1)) })),
        "柱に並走する間柱は割当領域の境界に残らない: {boundaries:?}"
    );

    let out = distribute_enclosed_wall_plates(&m).unwrap();
    assert!(
        !out.posts
            .contains_key(&sepika_core::ids::SecondaryMemberId(1)),
        "柱に並走する間柱は荷重を受けない"
    );
    assert_eq!(out.primary.len(), 2, "柱側の鉛直辺は主架構が受け続ける");
}

/// 中央間柱が梁の材軸中間にアンカーし、その位置にモデル節点が無い 1 構面。
/// ノードは四隅のみで、間柱端は節点を持たない。
fn midspan_post_bay() -> Model {
    let mut m = bay();
    let mut section = m.sections[2].clone();
    section.id = SectionId(3);
    section.name = "P".into();
    section.frame_use = Some(FrameSectionUse::Post);
    m.sections.push(section);
    m.nodes.retain(|n| n.id.0 < 4);
    m.unassigned_posts.push(SecondaryMember {
        display_local_axis: None,
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        gravity_end_shares: Some([0.5, 0.5]),
        post_distances: None,
        lateral_bracing_exclusions: None,
        id: SecondaryMemberId(0),
        kind: SecondaryMemberKind::Post,
        ends: sepika_core::model::SecondaryMemberEnds::Supported([
            sepika_core::model::SecondaryMemberAnchor {
                support: SupportMemberId::Primary(ElemId(2)),
                position: 0.5,
            },
            sepika_core::model::SecondaryMemberAnchor {
                support: SupportMemberId::Primary(ElemId(3)),
                position: 0.5,
            },
        ]),
        section: Some(SectionId(3)),
        name: "P1".into(),
    });
    m
}

#[test]
fn selected_unresolved_wall_support_blocks_dl_without_blocking_wall_weight() {
    use sepika_core::model::WallDlSupport;
    let mut model = bay();
    add_plate(&mut model, 0, [0, 1, 2, 3], [0.0; 4]);
    model.wall_plates[0].self_weight_shares.clear();
    model.wall_plates[0].dl_support = Some(WallDlSupport::LowerBeam);
    let initial = model.wall_plates[0].clone();
    let assignment = model.wall_assignment_regions.clone();
    for section in [None, Some(SectionId(2))] {
        model.elements[2].section = section;
        assert_eq!(
            dl_ratios(&model, &model.wall_plates[0]).unwrap(),
            vec![1.0, 0.0, 0.0, 0.0]
        );
        let error = distribute_enclosed_wall_plates(&model).err().unwrap();
        assert!(
            error.contains("壁版 0") && error.contains("ElemId(2)"),
            "{error}"
        );
        if section.is_some() {
            assert!(error.contains("用途"), "{error}");
            let weight = model.wall_weight(&model.wall_plates[0]).unwrap();
            assert!((weight.totals.design_n - full_weight()).abs() < 1e-6);
        }
        assert_eq!(model.wall_plates[0], initial);
        assert_eq!(model.wall_assignment_regions, assignment);
    }
    model.elements[2].section = Some(SectionId(1));
    model.elements[3].section = Some(SectionId(2));
    let loads = distribute_enclosed_wall_plates(&model).unwrap();
    assert_eq!(loads.primary.len(), 1);
    assert_eq!(loads.primary[0].elem, ElemId(2));
}

#[test]
fn 間柱端が梁中間にある壁版も割当領域の支持部材へ自重を配る() {
    let mut m = midspan_post_bay();
    m.rebuild_wall_assignment_regions();
    let regions: Vec<_> = m
        .wall_assignment_regions
        .regions
        .iter()
        .map(|region| (region.id, region.boundary.clone()))
        .collect();
    assert_eq!(regions.len(), 2, "中央間柱で 2 面");

    for (i, (region_id, boundary)) in regions.iter().enumerate() {
        let post_edge = boundary
            .iter()
            .position(|edge| edge.support == SupportMemberId::Secondary(SecondaryMemberId(0)))
            .expect("間柱が割当領域の境界辺になっている");
        let plate_id = WallPlateId(i as u32);
        let mut p = plate(i as u32);
        let mut shares = vec![0.0; boundary.len()];
        shares[post_edge] = 1.0;
        p.self_weight_shares = shares;
        m.wall_plates.push(p);
        m.wall_assignment_regions
            .get_mut(*region_id)
            .expect("直前に作った割当領域")
            .assignment = sepika_core::model::PlateAssignment::Plate(plate_id);
    }

    let shares = edge_shares_with(
        &m,
        &m.wall_plates[0],
        crate::cascade::SelfWeightBasis::Design,
    )
    .unwrap();
    assert_eq!(shares.len(), 1);
    assert_eq!(
        shares[0].support,
        SupportMemberId::Secondary(SecondaryMemberId(0))
    );

    let out = distribute_enclosed_wall_plates(&m).unwrap();
    let post = out
        .posts
        .get(&SecondaryMemberId(0))
        .expect("間柱が自重を受ける");
    let post_total: f64 = post
        .member_loads
        .iter()
        .map(|l| match *l {
            MemberLoadKind::Distributed { a, b, w1, w2 } => (w1 + w2) / 2.0 * (b - a),
            MemberLoadKind::Point { p, .. } => p,
        })
        .sum();
    assert!(
        (post_total - full_weight()).abs() / full_weight() < 1e-9,
        "2 枚合計で壁全体の自重が間柱へ渡る: {post_total}"
    );
    assert!(
        out.primary.is_empty(),
        "支持先を間柱に指定した辺は主架構へ配らない: {:?}",
        out.primary
    );
}
