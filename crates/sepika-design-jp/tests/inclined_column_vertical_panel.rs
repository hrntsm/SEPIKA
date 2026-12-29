//! Issue #764: 傾斜柱の材端力経路（鉛直パネル仮定）を実ソルバー応答で検証する。
//!
//! 独立期待値は製品の需要式を使わず、柱軸 n=(0.6,0,0.8) と直交方向
//! e=(0.8,0,-0.6)、実材軸と水平フランジ中心面の交点、加えた荷重の釣合いから求める。

use sepika_core::dof::Dof6Mask;
use sepika_core::ids::{ElemId, LoadCaseId, MaterialId, NodeId, SectionId};
use sepika_core::model::{
    ElementData, ElementKind, EndCondition, ForceRegime, FrameSectionUse, LoadCase, LocalAxis,
    Material, MaterialCategory, MemberLoad, MemberLoadKind, Model, NodalLoad, Node, RigidZone,
    Section,
};
use sepika_core::section_shape::SectionShape;
use sepika_design_jp::design_load::MemberLoadSource;
use sepika_design_jp::joint_wiring::{JointCheck, JointKind, PanelAxis};
use sepika_design_jp::{
    run_member_design_checks_from_saved_response, CheckOutcome, LoadTerm, MemberDesignCheckOptions,
};
use sepika_solver::statics::linear::{linear_static_once, superpose_static, StaticOnce};

const NZ: f64 = 0.8;
const NX: f64 = 0.6;
const DB: f64 = 580.0;

fn node(id: u32, coord: [f64; 3], restraint: Dof6Mask) -> Node {
    Node {
        id: NodeId(id),
        coord,
        restraint,
        mass: None,
        story: None,
        support_spring: None,
    }
}

fn material() -> Material {
    Material {
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
        id: MaterialId(0),
        name: "SN400B".into(),
        category: MaterialCategory::Steel,
        young: 205_000.0,
        poisson: 0.3,
        density: 0.0,
        shear: None,
        fc: None,
        fy: None,
    }
}

fn h_section(id: u32, shape: SectionShape, use_: FrameSectionUse) -> Section {
    let mut section = shape.to_section(SectionId(id), format!("S{id}"));
    section.frame_use = Some(use_);
    section.material = Some(MaterialId(0));
    section
}

fn member(id: u32, nodes: [u32; 2], section: u32, reference: [f64; 3]) -> ElementData {
    ElementData {
        id: ElemId(id),
        kind: ElementKind::Beam,
        nodes: smallvec::smallvec![NodeId(nodes[0]), NodeId(nodes[1])],
        section: Some(SectionId(section)),
        local_axis: LocalAxis {
            ref_vector: reference,
        },
        end_cond: [EndCondition::Fixed, EndCondition::Fixed],
        force_regime: ForceRegime::default(),
        rigid_zone: RigidZone::default(),
        end_offsets_mm: [[0.0; 3]; 2],
        plastic_zone: None,
        spring: None,
    }
}

/// 中央節点 O=(0,0,3000)、下柱 (-1800,0,600)→O、上柱 O→(1800,0,5400)。
/// 柱材軸は i→j が両方とも n=(0.6,0,0.8)。左右の水平梁は O から ±6000 mm。
/// `beam_offset_mm` は両梁の実材軸を鉛直にずらし、フランジ中心を O から非対称にする。
fn inclined_model(beam_offset_mm: f64) -> Model {
    let column_shape = SectionShape::SteelH {
        height: 400.0,
        width: 300.0,
        web_thick: 12.0,
        flange_thick: 40.0,
        root_r: Some(0.0),
    };
    let beam_shape = SectionShape::SteelH {
        height: 600.0,
        width: 200.0,
        web_thick: 11.0,
        flange_thick: 20.0,
        root_r: Some(0.0),
    };
    let mut beams = vec![
        member(2, [3, 0], 1, [0.0, 0.0, 1.0]),
        member(3, [0, 4], 1, [0.0, 0.0, 1.0]),
    ];
    if beam_offset_mm != 0.0 {
        for beam in &mut beams {
            beam.end_offsets_mm = [[0.0, 0.0, beam_offset_mm]; 2];
        }
    }
    let mut elements = vec![
        member(0, [1, 0], 0, [1.0, 0.0, 0.0]),
        member(1, [0, 2], 0, [1.0, 0.0, 0.0]),
    ];
    elements.extend(beams);
    Model {
        nodes: vec![
            node(0, [0.0, 0.0, 3000.0], Dof6Mask::FREE),
            node(1, [-1800.0, 0.0, 600.0], Dof6Mask::FIXED),
            node(2, [1800.0, 0.0, 5400.0], Dof6Mask::FREE),
            node(3, [-6000.0, 0.0, 3000.0], Dof6Mask::FREE),
            node(4, [6000.0, 0.0, 3000.0], Dof6Mask::FREE),
        ],
        sections: vec![
            h_section(0, column_shape, FrameSectionUse::Column),
            h_section(1, beam_shape, FrameSectionUse::Girder),
        ],
        materials: vec![material()],
        elements,
        load_cases: vec![LoadCase {
            origin: Default::default(),
            kind: Default::default(),
            id: LoadCaseId(1),
            name: "短期".into(),
            nodal: Vec::new(),
            member: Vec::new(),
        }],
        girder_torsion: sepika_core::model::GirderTorsionMode::Keep,
        ..Default::default()
    }
}

fn strong_check(response: &StaticOnce, model: &Model) -> Result<JointCheck, String> {
    axis_check(response, model, PanelAxis::Strong)
}

fn axis_check(response: &StaticOnce, model: &Model, axis: PanelAxis) -> Result<JointCheck, String> {
    let terms = [(LoadCaseId(1), 1.0)];
    let report = run_member_design_checks_from_saved_response(
        model,
        &response.member_forces,
        &response.panel_moments,
        &MemberDesignCheckOptions {
            term: LoadTerm::Short,
            load: MemberLoadSource::Response(&terms),
            steel_panel_column_face_forces: &response.steel_panel_column_face_forces,
            steel_panel_girder_face_forces: &response.steel_panel_girder_face_forces,
            rc_beam_qd1_face_forces: &response.girder_column_face_forces,
            ..Default::default()
        },
    )?;
    if matches!(model.sections[0].shape, Some(SectionShape::SteelBox { .. })) {
        let info: Vec<_> = report
            .diagnostics
            .iter()
            .filter(|d| d.code == "D07045")
            .collect();
        assert_eq!(info.len(), 1);
        assert_eq!(
            info[0].severity,
            sepika_core::diagnostic::DiagSeverity::Info
        );
        assert!(info[0]
            .message
            .contains(model.stress_cfg.steel_shear_combination.label()));
    }
    let mut rows: Vec<_> = report
        .joint_checks
        .into_iter()
        .filter(|row| {
            row.node == NodeId(0)
                && matches!(
                    row.kind,
                    JointKind::Panel {
                        axis: Some(actual),
                        ..
                    } if actual == axis
                )
        })
        .collect();
    let row = rows
        .pop()
        .ok_or_else(|| format!("{axis:?}の検定結果がありません"))?;
    match row.outcome {
        CheckOutcome::Checked(_) => Ok(row),
        CheckOutcome::Skipped { reason } => Err(reason),
    }
}

fn checked(result: Result<JointCheck, String>) -> sepika_design_jp::CheckResult {
    match result {
        Ok(row) => match row.outcome {
            CheckOutcome::Checked(check) => check,
            CheckOutcome::Skipped { reason } => panic!("未算定: {reason}"),
        },
        Err(reason) => panic!("未算定: {reason}"),
    }
}

fn pm(check: &sepika_design_jp::CheckResult) -> f64 {
    check.components[0]
        .detail
        .split("pM=")
        .nth(1)
        .unwrap()
        .split_whitespace()
        .next()
        .unwrap()
        .parse::<f64>()
        .unwrap()
}

fn close(actual: f64, expected: f64, tolerance: f64) {
    assert!(
        (actual - expected).abs() <= tolerance,
        "actual={actual}, expected={expected}, tolerance={tolerance}"
    );
}

fn solve_and_check(model: &Model) -> sepika_design_jp::CheckResult {
    let response = linear_static_once(model, LoadCaseId(1)).unwrap();
    checked(strong_check(&response, model))
}

/// 上端節点に加える全体力 F は、n 成分 N と e 成分 V に分かれる。
/// 接合節点の上下フランジ中心面は z=±db/2、交点は r_u=(zu/nz)n、r_l=(zl/nz)n。
/// 上端力 F に対し上柱の接合部への作用は F、下柱は -F。梁は無載荷で B=0。
/// したがって pM = -[(r_u-r_l)×F]·Y = -(db/nz) V。N の寄与は厳密に相殺される。
#[test]
fn inclined_column_pure_axial_force_has_no_spurious_panel_moment() {
    let mut model = inclined_model(50.0);
    let n = [NX, 0.0, NZ];
    model.load_cases[0].nodal = vec![NodalLoad::manual(
        NodeId(2),
        [100_000.0 * n[0], 0.0, 100_000.0 * n[2], 0.0, 0.0, 0.0],
    )];
    let check = solve_and_check(&model);
    assert!(check.basis.contains("鉛直パネル仮定"), "{}", check.basis);
    assert!(check.detail.contains("鉛直と仮定"), "{}", check.detail);
    close(pm(&check), 0.0, 1e-3);
    assert!(check.ratio() < 1e-12, "{}", check.ratio());
}

#[test]
fn inclined_square_panel_recovers_transverse_load_and_combines_both_ratios() {
    let mut model = inclined_model(0.0);
    model.sections[0] = h_section(
        0,
        SectionShape::SteelBox {
            height: 400.,
            width: 400.,
            thick: 16.,
            horizontal_thick: 16.,
            corner_r: Some(0.),
        },
        FrameSectionUse::Column,
    );
    model.load_cases[0].nodal = vec![NodalLoad::manual(
        NodeId(2),
        [16_000., 50_000., -12_000., 0., 0., 0.],
    )];
    let response = linear_static_once(&model, LoadCaseId(1)).unwrap();
    let ratio = |m: &Model, axis| checked(axis_check(&response, m, axis)).ratio();
    let first = ratio(&model, PanelAxis::Strong);
    let second = ratio(&model, PanelAxis::Weak);
    // 構面内20 kNの腕は725 mm、構面外50 kNの水平軸まわりの腕は580 mm。軸力は零。
    close(first, 0.01686957313929337, 1e-9);
    close(second, 0.03373914627858674, 1e-9);
    let vector = ratio(&model, PanelAxis::Combined);
    close(vector, 0.037721512290864505, 1e-9);
    model.stress_cfg.steel_shear_combination =
        sepika_core::model::SteelShearCombination::AbsoluteSum;
    let sum = ratio(&model, PanelAxis::Combined);
    close(sum, 0.05060871941788011, 1e-9);
}

#[test]
fn inclined_column_with_centered_beam_calculates_vertical_panel_demand() {
    let n = [NX, 0.0, NZ];
    let e = [NZ, 0.0, -NX];
    let v = 20_000.0;
    let mut model = inclined_model(0.0);
    model.load_cases[0].nodal = vec![NodalLoad::manual(
        NodeId(2),
        [
            100_000.0 * n[0] + v * e[0],
            0.0,
            100_000.0 * n[2] + v * e[2],
            0.0,
            0.0,
            0.0,
        ],
    )];
    let check = solve_and_check(&model);
    let expected = -(DB / NZ) * v;
    close(pm(&check), expected, 1e-3 * expected.abs());
}

#[test]
fn inclined_column_transverse_shear_and_bending_follow_actual_arm() {
    for v in [20_000.0, -35_000.0, 80_000.0] {
        let mut model = inclined_model(50.0);
        let e = [NZ, 0.0, -NX];
        model.load_cases[0].nodal = vec![NodalLoad::manual(
            NodeId(2),
            [v * e[0], 0.0, v * e[2], 0.0, 0.0, 0.0],
        )];
        let check = solve_and_check(&model);
        let expected = -(DB / NZ) * v;
        close(pm(&check), expected, 1e-3 * expected.abs().max(1.0));
    }
}

#[test]
fn inclined_column_axial_and_shear_signs_cancel_or_add_without_double_counting() {
    let n = [NX, 0.0, NZ];
    let e = [NZ, 0.0, -NX];
    let v = 20_000.0;
    let mut expected = Vec::new();
    for axial in [100_000.0, -100_000.0, 0.0] {
        let mut model = inclined_model(50.0);
        let force = [
            axial * n[0] + v * e[0],
            0.0,
            axial * n[2] + v * e[2],
            0.0,
            0.0,
            0.0,
        ];
        model.load_cases[0].nodal = vec![NodalLoad::manual(NodeId(2), force)];
        let check = solve_and_check(&model);
        expected.push(-(DB / NZ) * v);
        close(pm(&check), expected.last().copied().unwrap(), 1e-3);
    }
    // 同じ荷重状態の応答を符号付き係数で合成し、+V と -V の相殺を確認する。
    let mut plus = inclined_model(50.0);
    plus.load_cases[0].nodal = vec![NodalLoad::manual(
        NodeId(2),
        [v * e[0], 0.0, v * e[2], 0.0, 0.0, 0.0],
    )];
    let mut minus = plus.clone();
    minus.load_cases[0].nodal = vec![NodalLoad::manual(
        NodeId(2),
        [-v * e[0], 0.0, -v * e[2], 0.0, 0.0, 0.0],
    )];
    let rp = linear_static_once(&plus, LoadCaseId(1)).unwrap();
    let rm = linear_static_once(&minus, LoadCaseId(1)).unwrap();
    let combined = superpose_static(&[(&rp, 0.5), (&rm, 0.5)]).unwrap();
    let check = checked(strong_check(&combined, &plus));
    close(pm(&check), 0.0, 1e-6);
    let difference = superpose_static(&[(&rp, 0.5), (&rm, -0.5)]).unwrap();
    let check = checked(strong_check(&difference, &plus));
    close(pm(&check), -(DB / NZ) * v, 1e-3);
}

#[test]
fn inclined_column_asymmetric_flange_levels_use_each_real_boundary() {
    // 梁の実材軸を O から +50 mm 鉛直にずらすと、フランジ中心は O から +340 / -240 mm。
    // db は 580 mm のまま。上端力 R e と接合節点の節点力 P e を加える。
    // 上柱作用 = R e、下柱作用 = -(R+P) e、r_u=(255,0,340)、r_l=(-180,0,-240)。
    // pM = -[(r_u-r_l)×R e - r_l×P e]·Y = -(580/0.8)R - (240/0.8)P。
    let e = [NZ, 0.0, -NX];
    let (r, p) = (10_000.0, 25_000.0);
    let mut model = inclined_model(50.0);
    model.load_cases[0].nodal = vec![
        NodalLoad::manual(NodeId(2), [r * e[0], 0.0, r * e[2], 0.0, 0.0, 0.0]),
        NodalLoad::manual(NodeId(0), [p * e[0], 0.0, p * e[2], 0.0, 0.0, 0.0]),
    ];
    let response = linear_static_once(&model, LoadCaseId(1)).unwrap();
    // 回収した実境界断面が非対称な上下フランジ高さと一致することを先に確認する。
    let lower = response
        .steel_panel_column_face_forces
        .iter()
        .find(|row| row.element == ElemId(0))
        .unwrap();
    let upper = response
        .steel_panel_column_face_forces
        .iter()
        .find(|row| row.element == ElemId(1))
        .unwrap();
    close(lower.position_mm, 2700.0, 1e-9);
    close(upper.position_mm, 425.0, 1e-9);
    let check = checked(strong_check(&response, &model));
    let expected = -(DB / NZ) * r - (240.0 / NZ) * p;
    close(pm(&check), expected, 1e-3 * expected.abs());
}

#[test]
fn inclined_column_global_rotation_and_end_reversal_preserve_demand() {
    let e = [NZ, 0.0, -NX];
    let v = 30_000.0;
    let base = {
        let mut model = inclined_model(50.0);
        model.load_cases[0].nodal = vec![NodalLoad::manual(
            NodeId(2),
            [v * e[0], 0.0, v * e[2], 0.0, 0.0, 0.0],
        )];
        model
    };
    let expected = -(DB / NZ) * v;
    close(pm(&solve_and_check(&base)), expected, 1e-3);
    let angle = 37.0_f64.to_radians();
    let (s, c) = angle.sin_cos();
    let rotate = |p: [f64; 3]| [c * p[0] - s * p[1], s * p[0] + c * p[1], p[2]];
    let mut rotated = base.clone();
    for node in &mut rotated.nodes {
        node.coord = rotate(node.coord);
    }
    for element in &mut rotated.elements {
        element.local_axis.ref_vector = rotate(element.local_axis.ref_vector);
    }
    for load in &mut rotated.load_cases[0].nodal {
        let [fx, fy, fz, mx, my, mz] = load.values;
        load.values[0] = c * fx - s * fy;
        load.values[1] = s * fx + c * fy;
        load.values[2] = fz;
        load.values[3] = c * mx - s * my;
        load.values[4] = s * mx + c * my;
        load.values[5] = mz;
    }
    let rotated_check = solve_and_check(&rotated);
    close(pm(&rotated_check), expected, 1e-3);

    // 柱の i/j 順を反転し、局所端力の反転則に従う実応力を回収したモデルで比較する。
    // 反転したモデルは同じ実応答になるよう要素の節点順だけを変え、載荷は同じ節点に置く。
    let mut reversed = base.clone();
    for element in reversed.elements.iter_mut().take(2) {
        element.nodes.reverse();
    }
    let reversed_response = linear_static_once(&reversed, LoadCaseId(1)).unwrap();
    let reversed_lower = reversed_response
        .steel_panel_column_face_forces
        .iter()
        .find(|row| row.element == ElemId(0))
        .unwrap();
    let reversed_upper = reversed_response
        .steel_panel_column_face_forces
        .iter()
        .find(|row| row.element == ElemId(1))
        .unwrap();
    // 反転前は下柱 j端・上柱 i端。反転後は下柱 i端・上柱 j端で、実断面は同じ物理位置。
    close(reversed_lower.position_mm, 300.0, 1e-9);
    close(reversed_upper.position_mm, 2575.0, 1e-9);
    let reversed_check = solve_and_check(&reversed);
    // 採用柱の i→j 反転で主軸 b_a の向きも反転するため、符号付き pM は反転し絶対値は不変。
    close(pm(&reversed_check), -expected, 1e-3);
    let base_ratio = solve_and_check(&base).ratio();
    close(reversed_check.ratio(), base_ratio, 1e-12);
}

#[test]
fn inclined_column_concentrated_member_load_keeps_both_cut_sides() {
    // 上柱の上フランジ中心面（i端から340/0.8=425 mm）と同じ位置に e 方向の集中部材荷重を置く。
    // 切断側を荷重の上側に含めると上柱作用 R=P、下柱作用 -P で pM=-(db/nz)P。
    // 含めない側では上柱作用0、下柱作用 -P で pM=-(|zl|/nz)P=-(240/0.8)P。
    let e = [NZ, 0.0, -NX];
    let p = 15_000.0;
    let mut model = inclined_model(50.0);
    model.load_cases[0].member = vec![MemberLoad::manual(
        ElemId(1),
        e,
        MemberLoadKind::Point { a: 340.0 / NZ, p },
    )];
    let response = linear_static_once(&model, LoadCaseId(1)).unwrap();
    let row = response
        .steel_panel_column_face_forces
        .iter()
        .find(|row| row.element == ElemId(1))
        .unwrap();
    close(row.position_mm, 340.0 / NZ, 1e-9);
    let [i, j] = row.forces.each_ref().map(|side| side.as_ref().unwrap());
    // 集中荷重はe方向成分p。局所せん断の切断側で差が現れ、曲げは連続する。
    assert!((i[5] - j[5]).abs() < 1e-6 * p.max(1.0), "{i:?} {j:?}");
    assert!(((i[1] - j[1]).abs() - p).abs() < 1e-6 * p, "{i:?} {j:?}");
    let check = checked(strong_check(&response, &model));
    let expected_full = -(DB / NZ) * p;
    let expected_one_side = -(240.0 / NZ) * p;
    let actual = pm(&check).abs();
    assert!(
        (actual - expected_full.abs()).abs() <= 1e-3 * expected_full.abs()
            || (actual - expected_one_side.abs()).abs() <= 1e-3 * expected_one_side.abs(),
        "actual={actual}, full={expected_full}, one_side={expected_one_side}"
    );
    // 支配する検定は絶対値の大きい、荷重を上側切断片に含めた側でなければならない。
    close(actual, expected_full.abs(), 1e-3 * expected_full.abs());
}

#[test]
fn inclined_column_distributed_member_load_above_and_across_cut_is_included() {
    let e = [NZ, 0.0, -NX];
    let w = 50.0; // N/mm
    for (a, b) in [(300.0, 500.0), (400.0, 900.0), (1000.0, 1600.0)] {
        let mut model = inclined_model(50.0);
        model.load_cases[0].member = vec![MemberLoad::manual(
            ElemId(1),
            e,
            MemberLoadKind::Distributed { a, b, w1: w, w2: w },
        )];
        // 上柱のi端は接合節点。上フランジ中心面は材軸位置 s=340/0.8=425 mm。
        // 上柱作用は s>=425 の分布荷重合計、下柱作用は全分布荷重合計の負。
        // pM = -[(340/0.8)R_upper + (240/0.8)R_total]。
        let s_cut = 340.0 / NZ;
        let above_cut = (b - a.max(s_cut)).max(0.0) * w;
        let total = (b - a) * w;
        let expected = -((340.0 / NZ) * above_cut + (240.0 / NZ) * total);
        let check = solve_and_check(&model);
        close(pm(&check), expected, 1e-3 * expected.abs().max(1.0));
    }
}

#[test]
fn inclined_column_missing_or_nonfinite_boundary_forces_remain_unchecked() {
    let mut model = inclined_model(50.0);
    let e = [NZ, 0.0, -NX];
    let v = 20_000.0;
    model.load_cases[0].nodal = vec![NodalLoad::manual(
        NodeId(2),
        [v * e[0], 0.0, v * e[2], 0.0, 0.0, 0.0],
    )];
    let response = linear_static_once(&model, LoadCaseId(1)).unwrap();
    assert!(!response.steel_panel_column_face_forces.is_empty());
    let mut missing = response.clone();
    missing.steel_panel_column_face_forces.clear();
    let reason = strong_check(&missing, &model).unwrap_err();
    assert!(reason.contains("未取得"), "{reason}");
    let mut nonfinite = response.clone();
    for row in &mut nonfinite.steel_panel_column_face_forces {
        if row.element == ElemId(1) {
            row.forces[0] = Ok([f64::NAN, 0.0, 0.0, 0.0, 0.0, 0.0]);
        }
    }
    let reason = strong_check(&nonfinite, &model).unwrap_err();
    assert!(reason.contains("有限"), "{reason}");
}

#[test]
fn inclined_column_analysis_panel_moment_path_stays_out_of_scope() {
    // 傾斜柱の解析MSは本判断で拡張しない。MSを渡した場合は理由付き未算定。
    let model = inclined_model(50.0);
    let forces = [(ElemId(0), &[(0.0, [0.0; 6]), (1.0, [0.0; 6])][..])];
    let checks = sepika_design_jp::joint_wiring::collect_joint_checks_with_panel_moments(
        &model,
        &forces,
        &[(NodeId(0), [200e6, 100e6])],
        LoadTerm::Short,
    );
    assert!(checks.iter().any(|(_, _, outcome)| matches!(
        outcome,
        CheckOutcome::Skipped { reason } if reason.contains("解析MS") && reason.contains("未対応")
    )), "{checks:?}");
    // 材端力経路の公開入口でも、保存応答がなければ実境界断面力を補わず未算定。
    let checks = sepika_design_jp::joint_wiring::collect_joint_checks_with_panel_moments(
        &model,
        &forces,
        &[],
        LoadTerm::Short,
    );
    assert!(
        checks
            .iter()
            .any(|(_, label, outcome)| label.starts_with("パネルゾーン(S)")
                && matches!(outcome, CheckOutcome::Skipped { .. })),
        "{checks:?}"
    );
}

#[test]
fn inclined_column_design_applicability_is_checked_after_solver_recovers_response() {
    let n = [NX, 0.0, NZ];
    let mut base = inclined_model(50.0);
    base.load_cases[0].nodal = vec![NodalLoad::manual(
        NodeId(2),
        [100_000.0 * n[0], 0.0, 100_000.0 * n[2], 0.0, 0.0, 0.0],
    )];
    let assert_reason = |model: &Model, expected: &str| {
        let response = linear_static_once(model, LoadCaseId(1)).unwrap();
        for id in [ElemId(0), ElemId(1)] {
            assert!(
                response
                    .steel_panel_column_face_forces
                    .iter()
                    .any(|row| row.element == id),
                "{expected}: solver did not recover {id:?}"
            );
        }
        let reason = strong_check(&response, model).unwrap_err();
        assert!(reason.contains(expected), "{expected}: {reason}");
    };

    let mut thickness = base.clone();
    thickness.sections[0].panel_thickness = Some(13.0);
    assert_reason(&thickness, "有効パネル板厚");

    let mut grades = base.clone();
    let mut high_grade = grades.materials[0].clone();
    high_grade.id = MaterialId(1);
    high_grade.name = "SN490B".into();
    grades.materials.push(high_grade);
    let mut upper_section = grades.sections[0].clone();
    upper_section.id = SectionId(2);
    upper_section.material = Some(MaterialId(1));
    grades.sections.push(upper_section);
    grades.elements[1].section = Some(SectionId(2));
    assert!(solve_and_check(&grades).detail.contains("材料が異なります"));

    let mut axes = base.clone();
    axes.elements[1].local_axis.ref_vector = [0.99, 0.1, 0.0];
    assert!(solve_and_check(&axes)
        .detail
        .contains("断面の向きが異なります"));
}

#[test]
fn inclined_column_eccentric_axis_is_rejected_by_solver_geometry() {
    let n = [NX, 0.0, NZ];
    let mut model = inclined_model(50.0);
    model.load_cases[0].nodal = vec![NodalLoad::manual(
        NodeId(2),
        [100_000.0 * n[0], 0.0, 100_000.0 * n[2], 0.0, 0.0, 0.0],
    )];
    model.elements[0].end_offsets_mm[0] = [0.0, 0.0, 1.0];
    let response = linear_static_once(&model, LoadCaseId(1)).unwrap();
    assert!(
        response
            .steel_panel_column_face_forces
            .iter()
            .all(|row| row.element != ElemId(0) && row.element != ElemId(1)),
        "{:?}",
        response.steel_panel_column_face_forces
    );
    let reason = strong_check(&response, &model).unwrap_err();
    assert!(reason.contains("検定結果がありません"), "{reason}");
}

#[test]
fn inclined_pipe_uses_both_horizontal_moments_independently_of_reference_direction() {
    let mut model = inclined_model(0.0);
    model.sections[0] = h_section(
        0,
        SectionShape::SteelPipe {
            outer_dia: 400.,
            thick: 16.,
        },
        FrameSectionUse::Column,
    );
    for reference in [[1., 0., 0.], [0., 1., 0.], [1., 1., 0.]] {
        for column in &mut model.elements[..2] {
            column.local_axis.ref_vector = reference;
        }
        for (qy, expected) in [(0., 14_500_000.), (50_000., 32_422_985.67374695)] {
            model.load_cases[0].nodal = vec![NodalLoad::manual(
                NodeId(2),
                [76_000., qy, 68_000., 0., 0., 0.],
            )];
            let response = linear_static_once(&model, LoadCaseId(1)).unwrap();
            let check = checked(axis_check(&response, &model, PanelAxis::Combined));
            // 直交する水平軸まわりの偶力は14.5 kN·mと0または29 kN·m。
            close(pm(&check), expected, 1.0);
            assert!(check.basis.contains("傾斜柱・鉛直パネル仮定"));
        }
    }
}

fn right_face(model: &Model) -> Result<f64, String> {
    let adjacency = sepika_core::adjacency::NodeAdjacency::primary_frame(model);
    let [face, _] =
        sepika_core::face_distance::girder_column_faces(model, &model.elements[3], &adjacency)
            .unwrap();
    face.map(|face| face.position_mm)
}

#[test]
fn parallel_columns_require_a_shared_physical_end_and_opposite_directions() {
    let mut model = inclined_model(0.);
    close(right_face(&model).unwrap(), 250., 1e-9);
    model.elements[1].end_offsets_mm = [[0., 1000., 0.]; 2];
    assert!(right_face(&model).is_err());
    model.elements[1].end_offsets_mm = [[0.; 3]; 2];
    model.nodes[2].coord = model.nodes[1].coord;
    assert!(right_face(&model).is_err());
}

#[test]
fn projected_column_end_is_not_the_intersection_with_the_column_end_plane() {
    let mut model = inclined_model(0.);
    model.nodes[1].coord = [-260., 0., 2376.];
    model.nodes[2].coord = [260., 0., 3624.];
    model.sections[0] = h_section(
        0,
        SectionShape::SteelH {
            height: 480.,
            width: 300.,
            web_thick: 12.,
            flange_thick: 40.,
            root_r: Some(0.),
        },
        FrameSectionUse::Column,
    );
    // 側面交点の柱軸方向距離は100 mmで、柱長676 mmの内側。
    for index in [0, 1] {
        close(right_face(&model).unwrap(), 260., 1e-9);
        model.elements[index].nodes.reverse();
    }
    close(right_face(&model).unwrap(), 260., 1e-9);
}

#[test]
fn vertical_within_tolerance_recovers_both_cuts_and_preserves_the_check() {
    let mut model = inclined_model(0.);
    model.load_cases[0].nodal = vec![NodalLoad::manual(
        NodeId(2),
        [76_000., 0., 68_000., 0., 0., 0.],
    )];
    for dx_mm in [0., 1e-15, 1e-9, 1e-7] {
        model.nodes[1].coord[0] = -dx_mm;
        model.nodes[2].coord[0] = dx_mm;
        let response = linear_static_once(&model, LoadCaseId(1)).unwrap();
        assert_eq!(response.steel_panel_column_face_forces.len(), 2);
        let result = checked(strong_check(&response, &model));
        close(pm(&result).abs(), 44_080_000., 1.);
        assert_eq!(result.basis.contains("傾斜柱"), dx_mm > 1e-9);
    }
}

#[test]
fn panel_beam_cut_is_independent_of_the_physical_column_face_and_survives_superposition() {
    let mut model = inclined_model(0.);
    model.load_cases[0].nodal = vec![NodalLoad::manual(NodeId(4), [0., 0., -10_000., 0., 0., 0.])];
    let response = linear_static_once(&model, LoadCaseId(1)).unwrap();
    let combined = superpose_static(&[(&response, 2.), (&response, -0.5)]).unwrap();
    for (state, scale) in [(&response, 1.), (&combined, 1.5)] {
        for (rows, x, m) in [
            (&state.girder_column_face_forces, 250., 57_500_000.),
            (&state.steel_panel_girder_face_forces, 200., 58_000_000.),
        ] {
            let face = rows.iter().find(|(id, _)| *id == ElemId(3)).unwrap().1[0]
                .as_ref()
                .unwrap();
            close(face.face.position_mm, x, 1e-9);
            close(face.forces.as_ref().unwrap()[5].abs(), m * scale, 0.1);
        }
        let result = checked(strong_check(state, &model));
        assert!(result.detail.contains("下柱"));
    }
    let mut missing = response;
    missing.steel_panel_girder_face_forces.clear();
    assert!(strong_check(&missing, &model)
        .unwrap_err()
        .contains("未取得"));
}

#[test]
fn different_upper_column_warns_once_and_keeps_lower_column_strength_and_face() {
    for (lower_x, upper_x) in [(0., 0.), (0., 1800.), (-1800., 0.)] {
        let mut model = inclined_model(0.);
        model.nodes[1].coord[0] = lower_x;
        model.nodes[2].coord[0] = upper_x;
        model.load_cases[0].nodal = vec![NodalLoad::manual(
            NodeId(2),
            [16_000., 0., -12_000., 0., 0., 0.],
        )];
        let reference = solve_and_check(&model);
        let mut material = material();
        material.id = MaterialId(1);
        material.name = "SN490B".into();
        model.materials.push(material);
        let mut upper = h_section(
            2,
            SectionShape::SteelH {
                height: 300.,
                width: 200.,
                web_thick: 8.,
                flange_thick: 12.,
                root_r: Some(0.),
            },
            FrameSectionUse::Column,
        );
        upper.material = Some(MaterialId(1));
        model.sections.push(upper);
        model.elements[1].section = Some(SectionId(2));
        let response = linear_static_once(&model, LoadCaseId(1)).unwrap();
        let result = checked(strong_check(&response, &model));
        close(result.ratio(), reference.ratio(), 1e-9);
        let terms = [(LoadCaseId(1), 1.)];
        let report = run_member_design_checks_from_saved_response(
            &model,
            &response.member_forces,
            &response.panel_moments,
            &MemberDesignCheckOptions {
                term: LoadTerm::Short,
                load: MemberLoadSource::Response(&terms),
                steel_panel_column_face_forces: &response.steel_panel_column_face_forces,
                steel_panel_girder_face_forces: &response.steel_panel_girder_face_forces,
                ..Default::default()
            },
        )
        .unwrap();
        let notices = report
            .diagnostics
            .iter()
            .filter(|d| d.code == "D07046")
            .collect::<Vec<_>>();
        assert_eq!(notices.len(), 1);
        let notice = notices[0];
        assert_eq!(
            notice.severity,
            sepika_core::diagnostic::DiagSeverity::Warning
        );
        for expected in ["下柱 ID 0", "上柱 ID 1", "断面・板厚・材料", "下柱の断面"]
        {
            assert!(notice.message.contains(expected), "{notice:?}");
        }
        assert_eq!(
            notice.message.contains("材軸方向"),
            lower_x != 0. || upper_x != 0.
        );
    }
}
