//! 線形応答専用の区間展開。解析要素の番号を検定や建物編集へ渡さない。
use super::{
    solve_static_case, superpose_static, DofMap, Reducer, StaticOnce, StaticStiffness,
    SupportReactions,
};
use sepika_core::ids::{ElemId, LoadCaseId, NodeId, WallPlateId};
use sepika_core::model::NodalLoad;
use sepika_core::model::{
    ElementData, ElementKind, EndCondition, FrameSegment, LoadCase, MemberLoad, MemberLoadKind,
    Model, Node, ZoneSource,
};
use sepika_element::frame::member_load::verified_frame_section_response;
use sepika_element::frame::{
    beam::BeamElement,
    member_load::{clip_distributed, LoadedFrameSection},
};
use sepika_element::transform::LocalFrame;
use sepika_math::solver::SolveError;
use std::collections::{BTreeMap, HashMap};
use std::sync::Arc;

pub use crate::common::constraint::{MpcSource, PreparedDiaphragm, PreparedLink, PreparedMpc};
mod girder;
mod stiffness;
pub use girder::GirderCase;
pub(super) use stiffness::ParentBeam;
pub use stiffness::{PreparedAxial, StiffnessSteps};

#[derive(Debug)]
pub struct SegmentResponse {
    pub segment: FrameSegment,
    pub element: ElemId,
    /// 元材 i 端からの距離 \[mm\] と局所断面力 [N, N·mm]。境界は隣接区間と別に保持。
    pub forces: Vec<(f64, [f64; 6])>,
    /// 区間内の材軸比と断面力 [N, N·mm]。集中荷重の前後は同じ材軸比になる。
    pub samples: Vec<(f64, [f64; 6])>,
    section: Option<Box<LoadedFrameSection>>,
}

impl SegmentResponse {
    /// 描画点の元材 i 端からの距離 \[mm\] と局所断面力 [N, N·mm]。分割点は両区間で同じ距離を使う。
    pub fn samples_mm(&self) -> impl Iterator<Item = (f64, [f64; 6])> + '_ {
        let [lo, hi] = self.segment.range_mm;
        self.samples
            .iter()
            .map(move |&(xi, f)| (if xi == 1. { hi } else { lo + xi * (hi - lo) }, f))
    }
}

pub struct MemberCut {
    /// 通常位置の局所断面力 [N, N·mm]。境界では i 端側、元材端では材内側。
    pub forces: [f64; 6],
    /// 分割点または集中荷重による不連続点での j 端側 [N, N·mm]。
    pub j_side: Option<[f64; 6]>,
}

#[derive(Debug)]
pub struct SegmentLoads {
    pub name: String,
    pub nodal: Vec<NodalLoad>,
    pub member: Vec<MemberLoad>,
}

#[derive(Debug)]
pub struct SegmentAnalysis {
    /// 求解に使用した節点荷重と解析要素別の部材荷重。
    pub loads: SegmentLoads,
    pub support_reactions: Option<SupportReactions>,
    /// 節点番号順の変位 [mm, rad]。末尾に解析専用の交差節点を含む。
    pub disp: Vec<[f64; 6]>,
    /// 建物の部材番号ごとに i 端から並べた区間。
    pub members: BTreeMap<ElemId, Vec<SegmentResponse>>,
}

impl SegmentAnalysis {
    /// 元材 i 端からの距離 \[mm\] で N・Qy・Qz・Mx・My・Mz を返す。材外・未記録はエラー。
    pub fn member_cut_mm(&self, member: ElemId, x_mm: f64) -> Result<MemberCut, String> {
        let rows = self
            .members
            .get(&member)
            .ok_or("部材の解析結果がありません")?;
        let i = rows.partition_point(|r| r.segment.range_mm[1] < x_mm);
        let row = rows.get(i).ok_or("部材の範囲外です")?;
        let [lo, hi] = row.segment.range_mm;
        if !(lo..=hi).contains(&x_mm) {
            return Err("部材の範囲外です".into());
        }
        let mut points = row.samples_mm().filter(|(x, _)| *x == x_mm);
        if let Some((_, forces)) = points.next() {
            let j_side = if x_mm == hi && i + 1 < rows.len() {
                Some(
                    rows[i + 1]
                        .samples
                        .first()
                        .ok_or("分割点の断面力がありません")?
                        .1,
                )
            } else {
                points.next().map(|(_, f)| f)
            };
            return Ok(MemberCut { forces, j_side });
        }
        let forces = if let Some(section) = &row.section {
            // 距離を材軸比で往復すると、集中荷重の切断側が入れ替わることがある。
            let local_mm = x_mm - lo;
            if section.has_point_load_at(local_mm) {
                let at = |right| -> Result<[f64; 6], String> {
                    let [n, qy, qz, mx, my, mz] =
                        section.at_section_face_mm(local_mm, section.length_mm(), right)?;
                    Ok([n?, qy?, qz?, mx?, my?, mz?])
                };
                return Ok(MemberCut {
                    forces: at(false)?,
                    j_side: Some(at(true)?),
                });
            }
            section.at((x_mm - lo) / (hi - lo))?
        } else {
            let &(_, f) = row.samples.first().ok_or("断面力がありません")?;
            if !row.samples.iter().all(|(_, v)| *v == f) {
                return Err("区間内の断面力を復元できません".into());
            }
            f
        };
        Ok(MemberCut {
            forces,
            j_side: None,
        })
    }
}

/// 線形解析の柱・梁区間。方向別の長さは局所 y, z 変位順、材端条件は i, j 端順。
#[derive(Debug)]
pub struct PreparedBeam {
    pub steps: StiffnessSteps,
    pub axial: PreparedAxial,
    pub shear_n_mm2: f64,
    /// 個別倍率を適用した断面性能。順序は StiffnessSteps と共通。
    pub effective: [f64; 6],
    /// EIz, EIy [N·mm²]、GAy, GAz, EA \[N\]、GJ [N·mm²]。長期軸力無効化の適用前。
    pub rigidities: [f64; 6],
    /// 建物共通の剛域考慮を適用する前の算定値と出所。
    pub zone: sepika_core::model::RigidZone,
    pub length_mm: f64,
    pub arms_mm: [[f64; 2]; 2],
    pub flexible_mm: [f64; 2],
    /// 局所 x, y, z 軸回り。壁側柱の面内解放は別途適用。
    pub rotations: [[Option<EndCondition>; 3]; 2],
    pub column_base_end: Option<usize>,
    pub automatic_torsion_release: bool,
    pub post_translations: Option<[[bool; 3]; 2]>,
    pub wall_release_yz: Option<[f64; 2]>,
}

/// 元材の一つの解析区間。id は当該準備計算内だけで有効な解析要素番号。
#[derive(Debug)]
pub struct PreparedSegment {
    pub id: ElemId,
    pub segment: FrameSegment,
    /// 準備後の表示用。軸力だけを伝えるブレースでは None。
    pub beam: Option<Box<PreparedBeam>>,
    pub brace: Option<Box<PreparedAxial>>,
    length_mm: f64,
}

impl PreparedSegment {
    fn local_mm(&self, x_mm: f64) -> f64 {
        let [lo, hi] = self.segment.range_mm;
        if x_mm == hi {
            self.length_mm
        } else {
            x_mm - lo
        }
    }

    fn load(&self, source: &MemberLoad) -> Option<MemberLoad> {
        let [lo, hi] = self.segment.range_mm;
        let kind = match source.kind {
            MemberLoadKind::Point { a, p } => {
                // 応力の記録は集中荷重の左極限。分割点の荷重は手前の区間の j 端だけに置く。
                if a < lo || a > hi || (a == lo && !self.segment.original_ends[0]) {
                    return None;
                }
                MemberLoadKind::Point {
                    a: self.local_mm(a),
                    p,
                }
            }
            MemberLoadKind::Distributed { a, b, w1, w2 } => {
                if source.extent == sepika_core::model::MemberLoadExtent::FullLengthUniform {
                    return Some(MemberLoad {
                        elem: self.id,
                        kind: MemberLoadKind::Distributed {
                            a: 0.,
                            b: self.length_mm,
                            w1,
                            w2,
                        },
                        ..source.clone()
                    });
                }
                let [start, end, w1, w2] = clip_distributed(a, b, w1, w2, lo, hi)?;
                MemberLoadKind::Distributed {
                    a: self.local_mm(start),
                    b: self.local_mm(end),
                    w1,
                    w2,
                }
            }
        };
        Some(MemberLoad {
            elem: self.id,
            kind,
            extent: sepika_core::model::MemberLoadExtent::FixedDistance,
            ..source.clone()
        })
    }
}

fn internal_ends(data: &mut ElementData, [i, j]: [bool; 2]) {
    let zone = &mut data.rigid_zone;
    if !i {
        data.end_cond[0] = EndCondition::Fixed;
        zone.source_i = ZoneSource::Manual;
        if let Some(z) = &mut zone.local_z_source {
            z[0] = ZoneSource::Manual;
        }
        zone.length_i = 0.;
        zone.panel_offset_i = 0.;
        zone.face_i = Some(0.);
        if let Some(z) = &mut zone.local_z_mm {
            z[0] = 0.;
        }
    }
    if !j {
        data.end_cond[1] = EndCondition::Fixed;
        zone.source_j = ZoneSource::Manual;
        if let Some(z) = &mut zone.local_z_source {
            z[1] = ZoneSource::Manual;
        }
        zone.length_j = 0.;
        zone.panel_offset_j = 0.;
        zone.face_j = Some(0.);
        if let Some(z) = &mut zone.local_z_mm {
            z[1] = 0.;
        }
    }
}

struct Mesh {
    model: Model,
    parts: BTreeMap<ElemId, Vec<PreparedSegment>>,
    brace_normals: BTreeMap<NodeId, [f64; 3]>,
    parents: HashMap<ElemId, Arc<ParentBeam>>,
}

impl Mesh {
    fn recover_crossings(&self, result: &mut StaticOnce) -> Result<(), SolveError> {
        use sepika_core::geom::vec3::{dot, scale, sub};
        if self.brace_normals.is_empty() {
            return Ok(());
        }
        let support = result
            .support_reactions
            .take()
            .ok_or_else(|| SolveError::InvalidInput("交差節点の釣合いを確認できません".into()))?;
        let mut external = Vec::new();
        for (node, residual) in support.nodes {
            if let Some(&normal) = self.brace_normals.get(&node) {
                if residual.iter().any(|f| f.abs() > 1e-6) {
                    return Err(SolveError::InvalidInput(format!("X形ブレースの交差節点 #{} に軸力で負担できない面外荷重またはモーメントがあります",node.0)));
                }
                let d = &mut result.disp[node.index()];
                let u = [d[0], d[1], d[2]];
                d[..3].copy_from_slice(&sub(u, scale(normal, dot(normal, u))));
            } else {
                external.push((node, residual));
            }
        }
        result.support_reactions = SupportReactions::from_nodes(external);
        Ok(())
    }

    fn build(input: &Model) -> Result<Self, String> {
        let topology = input.linear_frame_topology()?;
        input.validate().map_err(|e| e.to_string())?;
        input.validate_local_frames()?;
        input.validate_member_load_directions()?;
        let expanded = sepika_core::wall_expand::with_wall_elements(input);
        let input = expanded.as_ref();
        let mut model = input.clone();
        if !input.elastic_members.is_empty() {
            let walls = sepika_core::model::WallSideColumnIndex::build(input);
            if walls
                .bindings()
                .iter()
                .any(|link| input.elastic_members.iter().any(|a| a.elem == link.column))
            {
                return Err("壁側柱の回転解放と個別の材端条件・剛性倍率は併用できません".into());
            }
        }
        if input.has_column_base_springs() {
            let walls = sepika_core::model::WallSideColumnIndex::build(input);
            if walls.bindings().iter().any(|link| {
                input
                    .element(link.column)
                    .is_some_and(|e| input.column_base_springs(e).is_some())
            }) {
                return Err("壁側柱の回転解放と柱脚ばねは併用できません".into());
            }
        }
        // 区間化後は、元材で解決した柱脚ばねを実際の下端を含む区間にのみ渡す。
        model.member_bases.clear();
        model.section_bases.clear();
        model.column_bases.clear();
        model.elastic_members.clear();
        let profiles = model.prepare_girder_profiles()?;
        model.girder_profiles.clear();
        model.edge_slabs.clear();
        model.frame_connections.clear();
        model.layout_rules.clear();
        for &coord in &topology.nodes_mm[input.nodes.len()..] {
            model.nodes.push(Node {
                id: NodeId(model.nodes.len() as u32),
                coord,
                restraint: Default::default(),
                story: None,
                mass: None,
                support_spring: None,
            });
        }
        for (&node, normal) in &topology.brace_normals {
            use sepika_core::dof::{Dof, Dof6Mask};
            // 軸力だけの交差節点は回転と面外並進が不定。面内への射影が一対一になる2自由度で解く。
            let drop = (0..3)
                .max_by(|&i, &j| normal[i].abs().total_cmp(&normal[j].abs()))
                .unwrap();
            let mut mask = Dof6Mask::FIXED;
            for (k, dof) in [Dof::Ux, Dof::Uy, Dof::Uz].into_iter().enumerate() {
                mask.set(dof, k == drop);
            }
            model.nodes[node.index()].restraint = mask;
        }
        let mut parents = HashMap::new();
        let mut parts = BTreeMap::new();
        for (member, spans) in topology.segments {
            let original = &input.elements[member.index()];
            let split = spans.len() > 1;
            if split
                && (original.end_offsets_mm != [[0.; 3]; 2]
                    || (input.has_member_end_sections(original) && !profiles.contains_key(&member)))
            {
                return Err(format!(
                    "部材 #{} の端部偏心・端部別断面を含む分割は未対応です",
                    member.0
                ));
            }
            let reinforced = input.stress_cfg.rc_frame_stiffness.slit
                != sepika_core::model::SlitStiffness::WeightOnly
                && spans.iter().any(|s| s.wall_planes.contains(&true));
            let custom = input.elastic_members.iter().find(|a| a.elem == member);
            let parent = if (split
                || custom.is_some()
                || reinforced
                || input.post_restraints(member).is_some()
                || input.column_base_springs(original).is_some())
                && original.kind == ElementKind::Beam
            {
                let parent = ParentBeam::new(original, input)?;
                let beam = &parent.beam;
                if split
                    && beam.full_span_girder_loads
                    && beam.rigid.bending_arms_mm() != [[0.; 2]; 2]
                {
                    return Err(format!(
                        "大梁 #{} の剛域と節点間全長の荷重換算を併用する分割は未対応です",
                        member.0
                    ));
                }
                Some(Arc::new(parent))
            } else {
                None
            };
            let mut rows = Vec::new();
            for mut segment in spans {
                let mut parent = parent.clone();
                if reinforced && segment.wall_planes.contains(&true) {
                    let resolved =
                        Arc::make_mut(parent.as_mut().ok_or("分割壁の取付部材が不正です")?);
                    resolved.steps.strips = resolved.beam.apply_wall_strips(
                        input,
                        original,
                        segment.wall_planes,
                        topology.full_strips_mm.get(&member).copied(),
                    )?;
                    resolved.steps.before_individual = resolved.beam.section_properties();
                }
                if let Some(a) = custom {
                    let resolved =
                        Arc::make_mut(parent.as_mut().ok_or("剛性倍率の対象が不正です")?);
                    resolved.apply_individual(a.factors);
                }
                if !split {
                    if let Some(beam) = parent {
                        parents.insert(member, beam);
                    }
                    let length_mm = input.member_length(original);
                    segment.range_mm = [0., length_mm];
                    rows.push(PreparedSegment {
                        beam: None,
                        brace: None,
                        id: member,
                        segment,
                        length_mm,
                    });
                    continue;
                }
                let mut data = original.clone();
                if !segment.original_ends[0] {
                    data.id = ElemId(model.elements.len() as u32);
                }
                data.nodes = segment.nodes.into_iter().collect();
                internal_ends(&mut data, segment.original_ends);
                let length_mm = model.member_length(&data);
                if let Some(beam) = &parent {
                    let arms = model.analysis_rigid_zone(&data).bending_arms_mm();
                    if arms.iter().any(|[i, j]| length_mm - i - j <= 1e-6) {
                        return Err(format!(
                            "部材 #{} の分割位置が剛域内または剛域端です",
                            member.0
                        ));
                    }
                    parents.insert(data.id, Arc::clone(beam));
                }
                let id = data.id;
                if id == member {
                    model.elements[id.index()] = data;
                } else {
                    model.elements.push(data);
                }
                rows.push(PreparedSegment {
                    beam: None,
                    brace: None,
                    id,
                    segment,
                    length_mm,
                });
            }
            if split && profiles.contains_key(&member) {
                let [i, j] = model.member_end_sections(member);
                model.set_member_end_sections(member, [i, None]);
                model.set_member_end_sections(rows.last().unwrap().id, [None, j]);
            }
            parts.insert(member, rows);
        }
        // 追加区間の部材番号や中間節点の階で、元材の重量条件を引き直さない。
        if parts.values().any(|rows| rows.len() > 1)
            && input
                .weight_settings
                .assignments
                .iter()
                .any(|a| matches!(a.value, sepika_core::model::WeightValue::SteelFactor(_)))
        {
            use sepika_core::model::{SupportMemberId::Primary, WeightComponent, WeightScope};
            model.weight_settings.assignments.clear();
            for (&member, rows) in &parts {
                if !input.weight_is_steel(Primary(member)) {
                    continue;
                }
                if let Some(a) =
                    input.weight_assignment(Primary(member), WeightComponent::Factor)?
                {
                    for part in rows {
                        let mut applied = a.clone();
                        applied.scope = WeightScope::Member(Primary(part.id));
                        model.weight_settings.assignments.push(applied);
                    }
                }
            }
        }
        for case in &mut model.load_cases {
            for load in std::mem::take(&mut case.member) {
                match parts.get(&load.elem) {
                    Some(rows) if rows.len() > 1 => {
                        case.member
                            .extend(rows.iter().filter_map(|part| part.load(&load)));
                    }
                    _ => case.member.push(load),
                }
            }
        }
        Ok(Self {
            model,
            parts,
            brace_normals: topology.brace_normals,
            parents,
        })
    }
}

/// 標準地震ケースの節点 ID 順の変位と、下層順の加力方向の層せん断力。
pub struct SegmentStoryResponse<'a> {
    pub dir: crate::statics::analysis::SeismicDir,
    pub disp: &'a [[f64; 6]],
    pub shear_n: &'a [f64],
}

/// 一つの準備済みモデルに限り、区間への展開と単独ケースの応答を共有する。
pub struct SegmentSolver {
    mesh: Mesh,
    cases: HashMap<LoadCaseId, StaticOnce>,
    frames: HashMap<ElemId, (LocalFrame, f64)>,
}

impl std::fmt::Debug for SegmentSolver {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("SegmentSolver")
            .field("cases", &self.cases.keys())
            .finish_non_exhaustive()
    }
}

/// 壁版から生成した要素の境界順の節点と、節点から壁面への剛体接続の腕（mm）。
#[derive(Debug)]
pub struct PreparedWall {
    pub id: ElemId,
    pub nodes: [NodeId; 4],
    pub arm_mm: [f64; 3],
}

/// 解析節点に直接設定された固定と、全体剛性行列に加える支点ばね。
#[derive(Debug, Default)]
pub struct PreparedSupport {
    pub fixed: sepika_core::dof::Dof6Mask,
    /// 全体軸順。並進 N/mm、回転 N·mm/rad。固定方向を含め加算しない成分は 0。
    pub spring: [f64; 6],
    pub foundation: Option<sepika_core::model::Foundation>,
}

impl Mesh {
    fn prepare_beams(&mut self) -> Result<(), String> {
        let Self {
            model,
            parents,
            parts,
            ..
        } = self;
        let sides = sepika_element::wall::side_column::SideColumnEdges::build(model);
        for part in parts.values_mut().flatten() {
            let data = &model.elements[part.id.index()];
            if data.kind == ElementKind::Brace {
                let brace = sepika_element::frame::truss::TrussElement::try_new(data, model)?;
                part.brace = Some(Box::new(PreparedAxial::new(model, data, brace.e, brace.a)));
                continue;
            }
            if data.kind != ElementKind::Beam {
                continue;
            }
            let (beam, steps, wall_release_yz) = match parents.get(&part.id) {
                Some(parent) => (
                    sepika_element::factory::elastic_segment_beam(&parent.beam, data, model),
                    parent.steps,
                    None,
                ),
                None => {
                    let ParentBeam { beam, steps } = ParentBeam::new(data, model)?;
                    (
                        beam,
                        steps,
                        sides.release_axis(data, model).map(|axis| axis.local_yz()),
                    )
                }
            };
            let rotations = beam.effective_rotations();
            part.beam = Some(Box::new(PreparedBeam {
                steps,
                axial: PreparedAxial::new(model, data, beam.e, beam.a),
                shear_n_mm2: beam.g,
                effective: beam.section_properties(),
                rigidities: beam.rigidities(),
                zone: data.rigid_zone,
                length_mm: beam.length,
                arms_mm: beam.bending_arms_mm(),
                flexible_mm: beam.flex_lengths_mm(),
                rotations,
                column_base_end: beam.column_base.map(|(end, _)| end),
                automatic_torsion_release: rotations[0][0] == Some(EndCondition::Pinned)
                    && beam.torsion_release[0]
                    && beam.rotations[0][0].is_none()
                    && beam.post_restraints.is_none(),
                post_translations: beam
                    .post_restraints
                    .map(|ends| ends.map(|end| [end[0], end[1], end[2]])),
                wall_release_yz,
            }));
        }
        Ok(())
    }

    fn prepared_supports(&self, map: &DofMap) -> BTreeMap<NodeId, PreparedSupport> {
        use sepika_core::dof::{structural_nodes, Dof6Mask, DOF_PER_NODE};
        let model = &self.model;
        let structural = structural_nodes(model);
        let mut supports = BTreeMap::new();
        for node in &model.nodes {
            if node.restraint == Dof6Mask::FREE
                || !structural[node.id.index()]
                || self.brace_normals.contains_key(&node.id)
                || model.is_automatic_seismic_master_restraint(node.id)
            {
                continue;
            }
            supports.insert(
                node.id,
                PreparedSupport {
                    fixed: node.restraint,
                    ..Default::default()
                },
            );
        }
        for (active, k) in crate::common::assemble::support_spring_terms(model, map) {
            let global = map.global(active as u32);
            let node = NodeId((global / DOF_PER_NODE) as u32);
            let support = supports.entry(node).or_default();
            support.spring[global % DOF_PER_NODE] = k;
        }
        for site in &model.foundations.sites {
            if let Some(support) = supports.get_mut(&site.support) {
                support.foundation = Some(site.clone());
            }
        }
        supports
    }
}

/// 準備後の全節点座標（mm）、剛床と剛体連結、壁エレメント、元材ごとに i 端から並べた解析区間。
#[derive(Debug)]
pub struct PreparedFrame {
    pub nodes_mm: Vec<[f64; 3]>,
    /// 支持する節点別。剛床代表の自動拘束と交差ブレースの面内化に使う固定は含まない。
    pub supports: BTreeMap<NodeId, PreparedSupport>,
    pub diaphragms: Vec<PreparedDiaphragm>,
    pub links: Vec<PreparedLink>,
    pub mpcs: Vec<PreparedMpc>,
    pub walls: BTreeMap<WallPlateId, PreparedWall>,
    /// 接合部節点と生成された仕口パネル要素の対応。
    pub panels: BTreeMap<NodeId, ElemId>,
    pub consider_rigid_zones: bool,
    eccentric_ends_mm: HashMap<ElemId, [[f64; 3]; 2]>,
    parts: BTreeMap<ElemId, Vec<PreparedSegment>>,
    segment_count: usize,
}

impl PreparedFrame {
    /// 元材の解析区間。軸材の対象外なら None。
    pub fn segments(&self, member: ElemId) -> Option<&[PreparedSegment]> {
        self.parts.get(&member).map(Vec::as_slice)
    }

    /// 解析区間の実材軸端（mm）。偏心のない区間は両端節点と一致する。
    pub fn axis_mm(&self, part: &PreparedSegment) -> [[f64; 3]; 2] {
        self.eccentric_ends_mm
            .get(&part.id)
            .copied()
            .unwrap_or_else(|| part.segment.nodes.map(|n| self.nodes_mm[n.index()]))
    }

    /// 壁・仕口などを含む解析節点数と、柱・梁・ブレースの解析区間数。
    pub fn mesh_counts(&self) -> (usize, usize) {
        (self.nodes_mm.len(), self.segment_count)
    }
}

impl SegmentSolver {
    /// 求解前の軸材・壁・仕口パネルと拘束を取り出す。要素の構築や位置の解決に失敗したら理由を返す。
    pub fn into_prepared_frame(mut self) -> Result<PreparedFrame, String> {
        let map = DofMap::build(&self.mesh.model);
        let supports = self.mesh.prepared_supports(&map);
        self.mesh.prepare_beams()?;
        let Mesh { model, parts, .. } = self.mesh;
        let mut panels = BTreeMap::new();
        let mut walls = BTreeMap::new();
        let mut eccentric_ends_mm = HashMap::new();
        for e in &model.elements {
            if e.kind == ElementKind::PanelZone {
                let &node = e.nodes.first().ok_or_else(|| {
                    format!("仕口パネル要素 #{} に接合部節点がありません", e.id.0)
                })?;
                panels.insert(node, e.id);
            } else if let Some(&plate) = model.generated_wall_origins.get(&e.id) {
                let nodes = e
                    .nodes
                    .as_slice()
                    .try_into()
                    .map_err(|_| format!("壁要素 #{} の境界が4節点ではありません", e.id.0))?;
                walls.insert(
                    plate,
                    PreparedWall {
                        id: e.id,
                        nodes,
                        arm_mm: model.wall_arm_mm(plate)?,
                    },
                );
            } else if e.end_offsets_mm != [[0.; 3]; 2] {
                let ends = model
                    .primary_frame_axis_end_positions(e)?
                    .ok_or_else(|| format!("要素 #{} の偏心後の材軸端がありません", e.id.0))?;
                eccentric_ends_mm.insert(e.id, ends);
            }
        }
        let constraints = Reducer::prepared_constraints(&model, &map);
        Ok(PreparedFrame {
            nodes_mm: model.nodes.into_iter().map(|node| node.coord).collect(),
            supports,
            diaphragms: constraints.diaphragms,
            links: constraints.links,
            mpcs: constraints.mpcs,
            walls,
            eccentric_ends_mm,
            panels,
            consider_rigid_zones: model.stress_cfg.consider_rigid_zones,
            segment_count: parts.values().map(Vec::len).sum(),
            parts,
        })
    }
    pub fn new(input: &Model) -> Result<Self, SolveError> {
        input
            .validate_load_case_ids()
            .map_err(SolveError::InvalidInput)?;
        let mesh = Mesh::build(input).map_err(SolveError::InvalidInput)?;
        sepika_math::parallelism::apply_to_faer();
        crate::statics::analysis::precheck::precheck_assembled(&mesh.model, input)?;
        Ok(Self {
            mesh,
            cases: HashMap::new(),
            frames: HashMap::new(),
        })
    }

    fn solve_cases(
        &mut self,
        name: &str,
        terms: &[(LoadCaseId, f64)],
    ) -> Result<LoadCase, SolveError> {
        let Mesh { model, parents, .. } = &self.mesh;
        let mut stiffness = [None, None];
        let mut system = None;
        let mut loads = None;
        for &(id, factor) in terms {
            let case = model.load_case(id).ok_or_else(|| {
                SolveError::InvalidInput(format!("荷重ケース {} がありません", id.0))
            })?;
            if !factor.is_finite() {
                return Err(SolveError::InvalidInput("荷重係数が非有限です".into()));
            }
            if crate::statics::analysis::is_empty_lateral_case(case) {
                return Err(SolveError::InvalidInput(format!(
                    "荷重ケース「{}」に水平力がありません",
                    case.name
                )));
            }
            let combined = loads.get_or_insert_with(|| LoadCase {
                nodal: Vec::new(),
                member: Vec::new(),
                name: name.into(),
                kind: case.kind,
                origin: case.origin,
                id: case.id,
            });
            if factor != 0. {
                combined.append_scaled_loads(case, factor);
            }
            if self.cases.contains_key(&id) {
                continue;
            }
            let (dofmap, reducer) = system.get_or_insert_with(|| {
                let map = DofMap::build(model);
                let reducer = Reducer::build(model, &map);
                (map, reducer)
            });
            let long = super::uses_long_axial_stiffness(model, case.kind);
            let fixed = &mut stiffness[usize::from(long)];
            if fixed.is_none() {
                *fixed = Some(StaticStiffness::build_with_segments(
                    model, dofmap, reducer, long, parents,
                )?);
            }
            let mut sections = HashMap::new();
            let mut result = solve_static_case(
                model,
                dofmap,
                reducer,
                case,
                fixed.as_ref(),
                self.cases.is_empty().then_some(&mut sections),
            )?;
            self.mesh.recover_crossings(&mut result)?;
            self.frames.extend(
                sections
                    .into_iter()
                    .map(|(id, s)| (id, (*s.frame(), s.length_mm()))),
            );
            self.cases.insert(id, result);
        }
        loads.ok_or_else(|| SolveError::InvalidInput("荷重組合せに項がありません".into()))
    }

    /// 準備済みの標準 EX または EY を単独で解く。層せん断力が欠けた場合はエラー。
    pub fn story_response(
        &mut self,
        id: LoadCaseId,
    ) -> Result<SegmentStoryResponse<'_>, SolveError> {
        let dir = self
            .mesh
            .model
            .load_case(id)
            .and_then(crate::statics::analysis::SeismicDir::from_standard_case)
            .ok_or_else(|| SolveError::InvalidInput("層応答には標準 EX・EY が必要です".into()))?;
        self.solve_cases("", &[(id, 1.)])?;
        let result = &self.cases[&id];
        let shear_n = result
            .story_shears
            .as_ref()
            .map(|axes| axes[dir.horizontal_index()].as_slice())
            .filter(|q| q.len() == self.mesh.model.layer_count() && q.iter().all(|n| n.is_finite()))
            .ok_or_else(|| SolveError::InvalidInput("層せん断力を全層で取得できません".into()))?;
        Ok(SegmentStoryResponse {
            dir,
            disp: &result.disp,
            shear_n,
        })
    }

    /// 同一ケースを集約済みの実効係数順に合成する。未定義のケースや非有限の応答はエラー。
    pub fn response(
        &mut self,
        name: &str,
        terms: &[(LoadCaseId, f64)],
    ) -> Result<SegmentAnalysis, SolveError> {
        let loads = self.solve_cases(name, terms)?;
        let parts = &self.mesh.parts;
        let sources = terms
            .iter()
            .map(|(id, k)| (&self.cases[id], *k))
            .collect::<Vec<_>>();
        let invalid = |reason| SolveError::InvalidInput(format!("荷重組合せ「{name}」: {reason}"));
        let response = superpose_static(&sources).map_err(|error| invalid(error.to_string()))?;
        if response.support_reactions.is_none() {
            return Err(invalid("支点反力を合成できません".into()));
        }
        let mut by_element = HashMap::<_, Vec<_>>::new();
        for load in &loads.member {
            by_element.entry(load.elem).or_default().push((1., load));
        }
        let mut forces: HashMap<_, _> = response.member_forces.into_iter().collect();
        let mut members = BTreeMap::new();
        for (&member, rows) in parts {
            let mut spans = Vec::new();
            for part in rows {
                let id = part.id;
                let segment = part.segment.clone();
                let [lo, hi] = segment.range_mm;
                let f = forces.remove(&id).ok_or_else(|| {
                    SolveError::InvalidInput(format!("解析区間 #{} の応力がありません", id.0))
                })?;
                let section = self
                    .frames
                    .get(&id)
                    .map(|(frame, length_mm)| {
                        let loads = by_element.get(&id).map_or(&[][..], Vec::as_slice);
                        verified_frame_section_response(frame, *length_mm, loads, &f)
                            .map(Box::new)
                            .map_err(|reason| super::element_error(id, reason))
                    })
                    .transpose()?;
                let samples = if let Some(section) = &section {
                    let length_mm = section.length_mm();
                    section
                        .section_force_samples_mm(16)
                        .map_err(|reason| super::element_error(id, reason))?
                        .into_iter()
                        .map(|(x_mm, v)| (x_mm / length_mm, v))
                        .collect()
                } else {
                    f.at.clone()
                };
                let forces =
                    f.at.into_iter()
                        .map(|(xi, values)| {
                            let x_mm = if xi == 1. { hi } else { lo + xi * (hi - lo) };
                            (x_mm, values)
                        })
                        .collect();
                spans.push(SegmentResponse {
                    section,
                    samples,
                    segment,
                    element: id,
                    forces,
                });
            }
            members.insert(member, spans);
        }
        Ok(SegmentAnalysis {
            loads: SegmentLoads {
                name: loads.name,
                nodal: loads.nodal,
                member: loads.member,
            },
            support_reactions: response.support_reactions,
            disp: response.disp,
            members,
        })
    }
}

/// 準備済みモデルで単独ケースの区間応答を計算する。
pub fn solve_segments(input: &Model, case_id: LoadCaseId) -> Result<SegmentAnalysis, SolveError> {
    let case = input.load_case(case_id).ok_or_else(|| {
        SolveError::InvalidInput(format!("荷重ケース {} がありません", case_id.0))
    })?;
    SegmentSolver::new(input)?.response(&case.name, &[(case_id, 1.)])
}
