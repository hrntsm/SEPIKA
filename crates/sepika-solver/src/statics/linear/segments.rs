//! 線形応答専用の区間展開。解析要素の番号を検定や建物編集へ渡さない。
use super::{solve_static_case, DofMap, Reducer, StaticStiffness, SupportReactions};
use sepika_core::ids::{ElemId, LoadCaseId, NodeId};
use sepika_core::model::{
    ElementData, ElementKind, EndCondition, FrameSegment, LoadCase, MemberLoad, MemberLoadKind,
    Model, Node, ZoneSource,
};
use sepika_element::frame::{
    beam::BeamElement,
    member_load::{clip_distributed, LoadedFrameSection},
};
use sepika_math::solver::SolveError;
use std::collections::{BTreeMap, HashMap};
use std::sync::Arc;

#[derive(Debug)]
pub struct SegmentResponse {
    pub segment: FrameSegment,
    pub element: ElemId,
    /// 元材 i 端からの距離 [mm] と局所断面力 [N, N·mm]。境界は隣接区間と別に保持。
    pub forces: Vec<(f64, [f64; 6])>,
    /// 区間内の材軸比と断面力 [N, N·mm]。集中荷重の前後は同じ材軸比になる。
    pub samples: Vec<(f64, [f64; 6])>,
    section: Option<Box<LoadedFrameSection>>,
}

impl SegmentResponse {
    /// 描画点の元材 i 端からの距離 [mm] と局所断面力 [N, N·mm]。分割点は両区間で同じ距離を使う。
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
pub struct SegmentAnalysis {
    /// 求解に使用した節点荷重と解析要素別の部材荷重。
    pub loads: LoadCase,
    pub support_reactions: Option<SupportReactions>,
    /// 節点番号順の変位 [mm, rad]。末尾に解析専用の交差節点を含む。
    pub disp: Vec<[f64; 6]>,
    /// 建物の部材番号ごとに i 端から並べた区間。
    pub members: BTreeMap<ElemId, Vec<SegmentResponse>>,
}

impl SegmentAnalysis {
    /// 元材 i 端からの距離 [mm] で N・Qy・Qz・Mx・My・Mz を返す。材外・未記録はエラー。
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

struct Part {
    id: ElemId,
    segment: FrameSegment,
    length_mm: f64,
}

impl Part {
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
            ..source.clone()
        })
    }
}

fn internal_ends(data: &mut ElementData, [i, j]: [bool; 2]) {
    let zone = &mut data.rigid_zone;
    if !i {
        data.end_cond[0] = EndCondition::Fixed;
        zone.source_i = ZoneSource::Manual;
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
    parts: BTreeMap<ElemId, Vec<Part>>,
    parents: HashMap<ElemId, Arc<BeamElement>>,
}

impl Mesh {
    fn build(input: &Model) -> Result<Self, String> {
        let topology = input.linear_frame_topology()?;
        input.validate().map_err(|e| e.to_string())?;
        input.validate_local_frames()?;
        input.validate_member_load_directions()?;
        if !input.wall_plates.is_empty()
            || input.elements.iter().any(|e| e.kind == ElementKind::Wall)
        {
            return Err("区間対応の線形解析は壁版・壁要素を含むモデルに未対応です".into());
        }
        let mut model = input.clone();
        model.frame_connections.clear();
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
        let mut parents = HashMap::new();
        let mut parts = BTreeMap::new();
        for (member, spans) in topology.segments {
            let original = &input.elements[member.index()];
            let split = spans.len() > 1;
            if split
                && (original.end_offsets_mm != [[0.; 3]; 2]
                    || input.has_member_end_sections(original))
            {
                return Err(format!(
                    "部材 #{} の端部偏心・端部別断面を含む分割は未対応です",
                    member.0
                ));
            }
            let parent = if split && original.kind == ElementKind::Beam {
                let beam = BeamElement::try_new(original, input)?;
                if beam.full_span_girder_loads && beam.rigid.bending_arms_mm() != [[0.; 2]; 2] {
                    return Err(format!(
                        "大梁 #{} の剛域と節点間全長の荷重換算を併用する分割は未対応です",
                        member.0
                    ));
                }
                Some(Arc::new(beam))
            } else {
                None
            };
            let mut rows = Vec::new();
            for mut segment in spans {
                if !split {
                    let length_mm = input.member_length(original);
                    segment.range_mm = [0., length_mm];
                    rows.push(Part {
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
                rows.push(Part {
                    id,
                    segment,
                    length_mm,
                });
            }
            parts.insert(member, rows);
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
            parents,
        })
    }
}

/// 準備済みの建物から1ケースを解く。荷重生成・剛域算定は元の一本に対して済ませる。
pub fn solve_segments(input: &Model, case_id: LoadCaseId) -> Result<SegmentAnalysis, SolveError> {
    input
        .validate_load_case_ids()
        .map_err(SolveError::InvalidInput)?;
    if input.load_case(case_id).is_some_and(|case| {
        case.kind == sepika_core::model::LoadCaseKind::Seismic
            || sepika_core::model::standard_seismic_case_axis(&case.name).is_some()
    }) {
        return Err(SolveError::InvalidInput(
            "区間解析では地震荷重を扱えません".into(),
        ));
    }
    let Mesh {
        model,
        parts,
        parents,
    } = Mesh::build(input).map_err(SolveError::InvalidInput)?;
    let case = model.load_case(case_id).ok_or_else(|| {
        SolveError::InvalidInput(format!("荷重ケース {} がありません", case_id.0))
    })?;
    sepika_math::parallelism::apply_to_faer();
    crate::statics::analysis::precheck::precheck_model(&model)?;
    let dofmap = DofMap::build(&model);
    let reducer = Reducer::build(&model, &dofmap);
    let stiffness = StaticStiffness::build_with_segments(
        &model,
        &dofmap,
        &reducer,
        case.kind.is_long_term(),
        &parents,
    )?;
    let mut sections = HashMap::new();
    let response = solve_static_case(
        &model,
        &dofmap,
        &reducer,
        case,
        Some(&stiffness),
        Some(&mut sections),
    )?;
    let mut forces: HashMap<_, _> = response.member_forces.into_iter().collect();
    let mut members = BTreeMap::new();
    for (member, rows) in parts {
        let mut spans = Vec::new();
        for Part { id, segment, .. } in rows {
            let [lo, hi] = segment.range_mm;
            let f = forces.remove(&id).ok_or_else(|| {
                SolveError::InvalidInput(format!("解析区間 #{} の応力がありません", id.0))
            })?;
            let section = sections.remove(&id).map(Box::new);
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
        loads: case.clone(),
        support_reactions: response.support_reactions,
        disp: response.disp,
        members,
    })
}
