//! 床面荷重の支持部材への分配と、重力荷重ケース内容への変換。

use crate::floor::{self, BeamLoad, LoadShape, LoadTarget};
use crate::secondary::{
    beam_span_candidates, best_span_position, resolve_nodal_to_primary, BeamSpanCandidate,
    SPAN_TOL_MM,
};
use sepika_core::geom::vec3::{dist, lerp};
use sepika_core::ids::{ElemId, NodeId};
use sepika_core::model::{
    ElementKind, LoadPurpose, MemberLoad, MemberLoadKind, Model, NodalLoad, Slab,
};
use std::collections::{HashMap, HashSet};

/// 節点対 (min,max) → 実 `Beam`（2 節点）要素の `ElemId` を引く索引。
pub fn beam_elem_map(model: &Model) -> HashMap<(NodeId, NodeId), ElemId> {
    let mut map = HashMap::new();
    for e in &model.elements {
        if e.kind == ElementKind::Beam && e.nodes.len() == 2 {
            map.entry(floor::span_node_key(e.nodes[0], e.nodes[1]))
                .or_insert(e.id);
        }
    }
    map
}

/// `distribute_region`/`distribute_slab_resolved` が返す `BeamLoad`を
/// 実部材へ解決して `out` へ積む。
fn push_resolved_loads(
    loads: Vec<BeamLoad>,
    beam_map: &HashMap<(NodeId, NodeId), ElemId>,
    out: &mut Vec<BeamLoad>,
) {
    let find_beam = |n0: NodeId, n1: NodeId| -> Option<ElemId> {
        beam_map.get(&floor::span_node_key(n0, n1)).copied()
    };
    for mut bl in loads {
        match bl.target {
            LoadTarget::Node(_) => out.push(bl),
            LoadTarget::Edge(_) => {
                continue;
            }
            LoadTarget::Span {
                nodes: [n0, n1], ..
            } => {
                if bl.elem == ElemId(u32::MAX) {
                    if let Some(elem) = find_beam(n0, n1) {
                        bl.elem = elem;
                    }
                }
                out.push(bl);
            }
            LoadTarget::Secondary { .. } => out.push(bl),
        }
    }
}

/// 外周スラブの標準床荷重を取付区間の等分布荷重 [N/mm] に変換する。
/// 用途が未指定なら固定荷重を用いる。対象階や支持部材を確定できなければエラーとする。
pub fn perimeter_beam_loads(
    model: &Model,
    purpose: Option<LoadPurpose>,
) -> Result<Vec<BeamLoad>, String> {
    let edges = model.resolve_edge_slabs()?;
    remaining_perimeter_loads(model, purpose, &edges)
}

pub fn remaining_perimeter_loads(
    model: &Model,
    purpose: Option<LoadPurpose>,
    edges: &[sepika_core::model::EdgeShape],
) -> Result<Vec<BeamLoad>, String> {
    let mut loads = Vec::new();
    for slab in
        sepika_core::model::perimeter_slabs_for_load(model, purpose).map_err(|e| e.to_string())?
    {
        let Some(story) = model.stories.iter().find(|s| s.id == slab.story) else {
            return Err(format!("外周スラブの階 {} が未解決です", slab.story.0));
        };
        let Some(standard) = story.standard_floor_load else {
            continue;
        };
        let w = standard.intensity(purpose) * slab.extent_mm;
        if w == 0.0 {
            continue;
        }
        let beam = model.element(slab.beam).expect("外周スラブの境界部材");
        let invalid = |reason: String| {
            format!(
                "外周スラブ（階 {}、支持部材 {}）: {reason}",
                slab.story.0, slab.beam.0
            )
        };
        model
            .element_section(beam)
            .ok_or_else(|| invalid("大梁用途を確認できません（断面なし）".into()))?
            .require_use(sepika_core::model::FrameSectionUse::Girder)
            .map_err(invalid)?;
        let len = model.member_length(beam);
        let mut spans = vec![slab.span];
        for [start, end] in edges
            .iter()
            .flat_map(|s| &s.supports)
            .filter(|s| s.beam == slab.beam)
            .flat_map(|s| &s.replaced_mm)
        {
            let (a, b) = (start / len, end / len);
            spans = spans
                .into_iter()
                .flat_map(|[lo, hi]| [[lo, hi.min(a)], [lo.max(b), hi]])
                .filter(|[u, v]| v > u)
                .collect();
        }
        for span in spans {
            loads.push(BeamLoad {
                wall_arm_mm: [0.; 3],
                elem: slab.beam,
                target: LoadTarget::Span {
                    nodes: [beam.nodes[0], beam.nodes[1]],
                    t: span,
                },
                shape: LoadShape::Uniform { w },
                cmq: floor::Cmq {
                    c_i: 0.0,
                    c_j: 0.0,
                    q_i: 0.0,
                    q_j: 0.0,
                },
            });
        }
    }
    Ok(loads)
}

/// 各床板について面荷重強度 `w_of(slab)` を境界へ分配し、`BeamLoad` 列を返す。
/// `w_of` は床板ごとの面荷重強度 [N/mm²]。
///
/// 分配は全床板を二次部材の逐次伝達
/// （[`crate::cascade`]）へ通す。床板の境界辺荷重のうち二次部材が受け持った
/// ぶんは反力として主架構へ渡り、残り（主架構の辺荷重）だけをここで解決する。
pub fn slab_beam_loads_with(
    model: &Model,
    w_of: impl Fn(&Slab) -> f64,
    include_secondary_self_weight: bool,
    beam_map: &HashMap<(NodeId, NodeId), ElemId>,
) -> Result<Vec<BeamLoad>, crate::floor::FloorDistributionError> {
    let transfer = crate::cascade::solve(model, &w_of, include_secondary_self_weight)?;
    transfer
        .validate_resolved_reactions()
        .map_err(crate::floor::FloorDistributionError::Support)?;
    Ok(transfer_loads(model, transfer, beam_map))
}

/// 床板荷重を直接または二次部材経由で受ける主架構の実部材を返す。支持部材が不明な非零反力があればエラー。
pub fn floor_load_receiving_members(model: &Model) -> Result<HashSet<ElemId>, String> {
    let transfer =
        crate::cascade::solve(model, |_| 1.0, false).map_err(|reason| reason.to_string())?;
    transfer.validate_resolved_reactions()?;
    let mut members = transfer
        .nodal_reaction_supports()
        .collect::<Result<HashSet<_>, _>>()?;
    let loads = transfer_loads(model, transfer, &beam_elem_map(model));
    if loads
        .iter()
        .any(|load| matches!(load.target, LoadTarget::Span { .. }) && load.elem == ElemId(u32::MAX))
    {
        return Err("床板の分配荷重に対応する主架構の部材を確認できません".into());
    }
    let (_, member_loads) = slab_load_case_content(model, &loads);
    members.extend(member_loads.into_iter().map(|load| load.elem));
    members.extend(model.edge_slabs.iter().flat_map(|s| s.supports()));
    Ok(members)
}

pub(crate) fn transfer_loads(
    model: &Model,
    mut transfer: crate::cascade::SecondaryTransfer,
    beam_map: &HashMap<(NodeId, NodeId), ElemId>,
) -> Vec<BeamLoad> {
    let mut beam_loads = Vec::new();
    push_resolved_loads(
        std::mem::take(&mut transfer.leftover_region_loads),
        beam_map,
        &mut beam_loads,
    );

    let (nodal_reactions, member_reactions) = transfer.primary_loads(model);
    for (node, r) in nodal_reactions {
        beam_loads.push(BeamLoad {
            wall_arm_mm: [0.; 3],
            elem: ElemId(u32::MAX),
            target: LoadTarget::Node(node),
            shape: LoadShape::Point { p: r, x: 0.0 },
            cmq: floor::Cmq {
                c_i: 0.0,
                c_j: 0.0,
                q_i: r,
                q_j: 0.0,
            },
        });
    }
    beam_loads.extend(member_reactions);

    beam_loads
}

/// `BeamLoad` 列を荷重ケースへ書き込める `NodalLoad`/`MemberLoad` へ変換する。
pub fn slab_load_case_content(
    model: &Model,
    beam_loads: &[BeamLoad],
) -> (Vec<NodalLoad>, Vec<MemberLoad>) {
    const DIR: [f64; 3] = [0.0, 0.0, -1.0];
    let mut nodal = Vec::new();
    let mut member = Vec::new();

    fn push_dist(member: &mut Vec<MemberLoad>, elem: ElemId, a: f64, b: f64, w1: f64, w2: f64) {
        if b - a <= 1e-9 {
            return;
        }
        member.push(MemberLoad::auto(
            elem,
            DIR,
            MemberLoadKind::Distributed { a, b, w1, w2 },
        ));
    }

    fn emit_shape(
        member: &mut Vec<MemberLoad>,
        elem: ElemId,
        a0: f64,
        len_e: f64,
        flip: bool,
        shape: &LoadShape,
    ) {
        match *shape {
            LoadShape::Uniform { w } => push_dist(member, elem, a0, a0 + len_e, w, w),
            LoadShape::Linear { w_i, w_j } => {
                let (w1, w2) = if flip { (w_j, w_i) } else { (w_i, w_j) };
                push_dist(member, elem, a0, a0 + len_e, w1, w2);
            }
            LoadShape::Triangle { w0 } => {
                let mid = len_e / 2.0;
                push_dist(member, elem, a0, a0 + mid, 0.0, w0);
                push_dist(member, elem, a0 + mid, a0 + len_e, w0, 0.0);
            }
            LoadShape::Trapezoid { w0, a, b } => {
                push_dist(member, elem, a0, a0 + a, 0.0, w0);
                push_dist(member, elem, a0 + a, a0 + a + b, w0, w0);
                push_dist(member, elem, a0 + a + b, a0 + len_e, w0, 0.0);
            }
            LoadShape::Point { p, x } => {
                let xx = if flip { len_e - x } else { x };
                member.push(MemberLoad::auto(
                    elem,
                    DIR,
                    MemberLoadKind::Point { a: a0 + xx, p },
                ));
            }
        }
    }

    /// 線分に沿った荷重強度 [N/mm]（線分始点からの距離 `x`）。`Point` は強度を持たない。
    fn line_intensity(shape: &LoadShape, len: f64, x: f64) -> f64 {
        match *shape {
            LoadShape::Uniform { w } => w,
            LoadShape::Linear { w_i, w_j } => {
                if len <= 1e-9 {
                    w_i
                } else {
                    w_i + (w_j - w_i) * (x / len)
                }
            }
            LoadShape::Triangle { w0 } => {
                let mid = len / 2.0;
                if x <= mid {
                    if mid <= 1e-9 {
                        0.0
                    } else {
                        w0 * (x / mid)
                    }
                } else if len - mid <= 1e-9 {
                    0.0
                } else {
                    w0 * ((len - x) / (len - mid))
                }
            }
            LoadShape::Trapezoid { w0, a, b } => {
                if x < a {
                    if a <= 1e-9 {
                        w0
                    } else {
                        w0 * (x / a)
                    }
                } else if x <= a + b {
                    w0
                } else {
                    let tail = len - (a + b);
                    if tail <= 1e-9 {
                        w0
                    } else {
                        w0 * ((len - x) / tail)
                    }
                }
            }
            LoadShape::Point { .. } => 0.0,
        }
    }

    /// 荷重強度が折れる位置（線分始点からの距離）。区間をここで割ると各片が線形になる。
    fn shape_breakpoints(shape: &LoadShape, len: f64) -> Vec<f64> {
        match *shape {
            LoadShape::Uniform { .. } | LoadShape::Linear { .. } => Vec::new(),
            LoadShape::Triangle { .. } => vec![len / 2.0],
            LoadShape::Trapezoid { a, b, .. } => vec![a, a + b],
            LoadShape::Point { x, .. } => vec![x],
        }
    }

    /// 線分 `p0`→`p1` に載る荷重を、それを覆う大梁へ割り付ける。
    /// 線分の全長を覆えなかった場合は `false` を返す。
    fn emit_along_segment(
        candidates: &[BeamSpanCandidate],
        member: &mut Vec<MemberLoad>,
        p0: [f64; 3],
        p1: [f64; 3],
        shape: &LoadShape,
    ) -> bool {
        if let (Some((e0, a0)), Some((e1, a1))) = (
            best_span_position(candidates, p0, SPAN_TOL_MM),
            best_span_position(candidates, p1, SPAN_TOL_MM),
        ) {
            if e0 == e1 {
                let len = (a1 - a0).abs();
                if len > 1e-9 {
                    emit_shape(member, e0, a0.min(a1), len, a0 > a1, shape);
                }
                return true;
            }
        }
        let len = dist(p0, p1);
        if len <= 1e-9 {
            return false;
        }
        let cover = crate::secondary::beams_along_segment_with(candidates, p0, p1, SPAN_TOL_MM);
        if cover.is_empty() {
            return false;
        }
        if !crate::secondary::coverage_covers_full(&cover, len, SPAN_TOL_MM) {
            return false;
        }

        let mut breaks = shape_breakpoints(shape, len);
        breaks.retain(|x| *x > 0.0 && *x < len);
        let mut point_placed = false;
        for c in &cover {
            let mut cuts = vec![c.seg[0], c.seg[1]];
            cuts.extend(
                breaks
                    .iter()
                    .copied()
                    .filter(|x| *x > c.seg[0] && *x < c.seg[1]),
            );
            cuts.sort_by(f64::total_cmp);
            let span = c.seg[1] - c.seg[0];
            let to_elem = |x: f64| -> f64 {
                if span <= 1e-9 {
                    c.elem_pos[0]
                } else {
                    c.elem_pos[0] + (x - c.seg[0]) / span * (c.elem_pos[1] - c.elem_pos[0])
                }
            };
            if let LoadShape::Point { p, x } = *shape {
                if !point_placed && x >= c.seg[0] && x <= c.seg[1] {
                    member.push(MemberLoad::auto(
                        c.elem,
                        DIR,
                        MemberLoadKind::Point { a: to_elem(x), p },
                    ));
                    point_placed = true;
                }
                continue;
            }
            for w in cuts.windows(2) {
                let (x0, x1) = (w[0], w[1]);
                if x1 - x0 <= 1e-9 {
                    continue;
                }
                let (mut a, mut b) = (to_elem(x0), to_elem(x1));
                let (mut w1, mut w2) = (
                    line_intensity(shape, len, x0),
                    line_intensity(shape, len, x1),
                );
                if a > b {
                    std::mem::swap(&mut a, &mut b);
                    std::mem::swap(&mut w1, &mut w2);
                }
                push_dist(member, c.elem, a, b, w1, w2);
            }
        }
        true
    }

    fn simple_reactions(shape: &LoadShape, len: f64) -> (f64, f64) {
        match *shape {
            LoadShape::Uniform { w } => {
                crate::simple_beam::linear_load_reactions(0.0, len, w, w, len).into()
            }
            LoadShape::Linear { w_i, w_j } => {
                crate::simple_beam::linear_load_reactions(0.0, len, w_i, w_j, len).into()
            }
            LoadShape::Triangle { w0 } => {
                let total = w0 * len / 2.0;
                (total / 2.0, total / 2.0)
            }
            LoadShape::Trapezoid { w0, a, b } => {
                let total = w0 * (a + b);
                (total / 2.0, total / 2.0)
            }
            LoadShape::Point { p, x } => {
                if len <= 1e-9 {
                    (p / 2.0, p / 2.0)
                } else {
                    crate::simple_beam::static_reactions(&MemberLoadKind::Point { p, a: x }, len)
                }
            }
        }
    }
    let candidates = std::cell::LazyCell::new(|| beam_span_candidates(model));
    let emit_nodal = |nodal: &mut Vec<NodalLoad>, n0, n1, p0, p1, shape: &LoadShape| {
        let (r0, r1) = simple_reactions(shape, dist(p0, p1));
        for (n, r) in [(n0, r0), (n1, r1)] {
            if r.abs() > 1e-9 {
                nodal.push(NodalLoad::auto(n, [0., 0., -r, 0., 0., 0.]));
            }
        }
    };
    for bl in beam_loads {
        match bl.target {
            LoadTarget::Node(n) => {
                let LoadShape::Point { p, .. } = bl.shape else {
                    continue;
                };
                nodal.push(NodalLoad::auto(n, [0.0, 0.0, -p, 0.0, 0.0, 0.0]));
            }
            LoadTarget::Edge(_) => {
                let Some(elem) = model.element(bl.elem) else {
                    continue;
                };
                let l = model.member_length(elem);
                if l <= 1e-9 {
                    continue;
                }
                emit_shape(&mut member, elem.id, 0.0, l, false, &bl.shape);
            }
            LoadTarget::Span { nodes: [n0, n1], t } => {
                if let Some(elem) = model.element(bl.elem) {
                    let length = model.member_length(elem);
                    let a = t[0] * length;
                    let b = t[1] * length;
                    let first = member.len();
                    emit_shape(
                        &mut member,
                        elem.id,
                        a.min(b),
                        (a - b).abs(),
                        a > b,
                        &bl.shape,
                    );
                    for load in &mut member[first..] {
                        load.wall_arm_mm = bl.wall_arm_mm;
                    }
                    continue;
                }
                let full = (t[0] - 0.0).abs() <= 1e-9 && (t[1] - 1.0).abs() <= 1e-9;
                let (Some(node0), Some(node1)) =
                    (model.nodes.get(n0.index()), model.nodes.get(n1.index()))
                else {
                    continue;
                };
                let (p0, p1) = if full {
                    (node0.coord, node1.coord)
                } else {
                    (
                        lerp(node0.coord, node1.coord, t[0]),
                        lerp(node0.coord, node1.coord, t[1]),
                    )
                };
                if !emit_along_segment(&candidates, &mut member, p0, p1, &bl.shape) {
                    emit_nodal(&mut nodal, n0, n1, p0, p1, &bl.shape);
                }
            }
            LoadTarget::Secondary { member: sm_id, t } => {
                let Some(sm) = model.secondary_member(sm_id) else {
                    continue;
                };
                let Some((a, b, _)) = model.secondary_member_axis(sm) else {
                    continue;
                };
                let p0 = lerp(a, b, t[0]);
                let p1 = lerp(a, b, t[1]);
                if emit_along_segment(&candidates, &mut member, p0, p1, &bl.shape) {
                    continue;
                }
                let find = |p: [f64; 3]| {
                    model
                        .nodes
                        .iter()
                        .find(|n| sepika_core::geom::vec3::dist(n.coord, p) <= SPAN_TOL_MM)
                        .map(|n| n.id)
                };
                let (Some(n0), Some(n1)) = (find(p0), find(p1)) else {
                    continue;
                };
                emit_nodal(&mut nodal, n0, n1, p0, p1, &bl.shape);
            }
        }
    }

    let (nodal, extra_member) = resolve_nodal_to_primary(model, nodal, SPAN_TOL_MM);
    member.extend(extra_member);
    (nodal, member)
}

/// 材料密度から床板本体の物理重量 `[N]` を支持部材へ分配する。
/// 設計単位重量の採用可否とは独立。参照・密度・形状・二次部材の支持異常はエラー。
pub fn physical_self_weight_loads(
    model: &Model,
) -> Result<Vec<BeamLoad>, crate::floor::FloorDistributionError> {
    model
        .validate_wall_primary_materials()
        .map_err(crate::floor::FloorDistributionError::SelfWeight)?;
    let mut intensity = HashMap::new();
    for slab in &model.slabs {
        let w = model
            .slab_physical_self_weight_intensity(slab)
            .map_err(crate::floor::FloorDistributionError::SelfWeight)?;
        intensity.insert(slab.id, w);
    }
    let transfer = crate::cascade::solve(model, |s| intensity[&s.id], false)?;
    transfer
        .validate_resolved_reactions()
        .map_err(crate::floor::FloorDistributionError::SelfWeight)?;
    Ok(transfer_loads(model, transfer, &beam_elem_map(model)))
}

pub(crate) fn accumulate_synced_self_weight(
    model: &Model,
    mut add: impl FnMut(crate::cascade::SelfWeightBasis, Option<ElemId>, NodeId, f64),
) -> Result<(), String> {
    for slab in &model.slabs {
        crate::floor::distribute_slab(model, slab).map_err(|e| e.to_string())?;
    }
    let design_loads = slab_beam_loads_with(
        model,
        |s| {
            model
                .slab_self_weight_intensity(s)
                .expect("検証済みの床板設計自重")
        },
        false,
        &beam_elem_map(model),
    )
    .map_err(|e| e.to_string())?;
    let physical_loads = physical_self_weight_loads(model).map_err(|e| e.to_string())?;
    let edges = model.resolve_edge_slabs()?;
    use crate::cascade::SelfWeightBasis;
    use crate::edge_slab::{member_loads, EdgeCase};
    for (loads, basis, case) in [
        (&design_loads, SelfWeightBasis::Design, EdgeCase::Dead),
        (
            &physical_loads,
            SelfWeightBasis::MassEquiv,
            EdgeCase::Physical,
        ),
    ] {
        let (nodal, mut member) = slab_load_case_content(model, loads);
        member.extend(member_loads(model, &edges, case)?);
        for load in nodal {
            add(basis, None, load.node, -load.values[2]);
        }
        for load in member {
            let element = model
                .element(load.elem)
                .ok_or("床板の支持部材を解決できません")?;
            let (ri, rj) =
                crate::floor::simple_reactions(&load.kind, model.member_length(element))?;
            add(basis, Some(element.id), element.nodes[0], ri);
            add(basis, Some(element.id), element.nodes[1], rj);
        }
    }
    Ok(())
}

#[cfg(test)]
mod perimeter_tests {
    use super::*;
    use sepika_core::ids::{SectionId, StoryId};
    use sepika_core::model::{
        ElementData, EndCondition, ForceRegime, LocalAxis, Node, Section, StandardFloorLoad, Story,
    };

    fn check_partial_replacement(mut model: Model) {
        use sepika_core::ids::MaterialId;
        use sepika_core::model::{
            EdgeContinuity, EdgePlan, EdgeSlab, EdgeTip, FrameSectionUse, Material,
            MaterialCategory,
        };
        model.materials.push(Material {
            id: MaterialId(0),
            name: "Fc21".into(),
            category: MaterialCategory::Concrete,
            young: 21000.,
            poisson: 0.2,
            density: 2.4e-9,
            shear: None,
            fc: Some(21.),
            fy: None,
            concrete_class: Default::default(),
            approved_rebar: Default::default(),
            strength_factor: None,
        });
        let mut section = Section::zero(SectionId(2), "S1".into());
        section.frame_use = Some(FrameSectionUse::Slab);
        section.thickness = Some(150.);
        section.material = Some(MaterialId(0));
        model.sections.push(section);
        let strip = |depth_mm| EdgePlan::Strip {
            left: false,
            balcony: true,
            profile_mm: vec![[1500., depth_mm], [4500., depth_mm]],
        };
        model.edge_slabs.push(EdgeSlab {
            group: None,
            beam: ElemId(0),
            section: SectionId(2),
            plan: strip(1800.),
            finish_n_mm2: 0.,
            frame_n_mm2: 0.0018,
            seismic_n_mm2: 0.0006,
            tip: EdgeTip::LineNPerMm(0.),
            continuity: EdgeContinuity::Auto,
            replace_perimeter: false,
        });
        let loads = |m: &Model| perimeter_beam_loads(m, Some(LoadPurpose::Frame));
        assert!(loads(&model).unwrap_err().contains("重複"));
        model.edge_slabs[0].replace_perimeter = true;
        let remaining = loads(&model).unwrap();
        assert_eq!(remaining.len(), 2);
        for (load, span) in remaining.iter().zip([[0., 0.25], [0.75, 1.]]) {
            assert!(matches!(load.target, LoadTarget::Span {t,..} if t == span));
            assert!(matches!(load.shape, LoadShape::Uniform { w } if (w-1.8).abs()<1e-12));
        }
        model.edge_slabs[0].plan = strip(100.);
        assert!(loads(&model).unwrap_err().contains("出より小さい"));
    }

    #[test]
    #[allow(clippy::field_reassign_with_default)]
    fn perimeter_slab_overhang_and_line_load_use_projected_column_dimension() {
        let mut model = Model::default();
        model.nodes = [
            [0.0, 0.0, 3000.0],
            [6000.0, 0.0, 3000.0],
            [6000.0, 4000.0, 3000.0],
            [0.0, 4000.0, 3000.0],
            [0.0, 0.0, 0.0],
            [6000.0, 0.0, 0.0],
        ]
        .into_iter()
        .enumerate()
        .map(|(index, coord)| Node {
            id: NodeId(index as u32),
            coord,
            restraint: Default::default(),
            mass: None,
            story: None,
            support_spring: None,
        })
        .collect();
        let element = |id: u32, nodes: [u32; 2], section: u32, ref_vector: [f64; 3]| ElementData {
            id: ElemId(id),
            kind: ElementKind::Beam,
            nodes: nodes.into_iter().map(NodeId).collect(),
            section: Some(SectionId(section)),
            local_axis: LocalAxis { ref_vector },
            end_cond: [EndCondition::Fixed; 2],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        };
        model.elements = vec![
            element(0, [0, 1], 0, [0.0, 0.0, 1.0]),
            element(1, [0, 4], 1, [1.0, 0.0, 0.0]),
            element(2, [1, 5], 1, [1.0, 0.0, 0.0]),
        ];
        model.sections = vec![
            Section {
                id: SectionId(0),
                name: "B".into(),
                frame_use: Some(sepika_core::model::FrameSectionUse::Girder),
                depth: 400.0,
                width: 200.0,
                ..Section::zero(SectionId(0), "B".into())
            },
            Section {
                id: SectionId(1),
                name: "C".into(),
                frame_use: Some(sepika_core::model::FrameSectionUse::Column),
                depth: 400.0,
                width: 600.0,
                ..Section::zero(SectionId(1), "C".into())
            },
        ];
        for (i, ends) in [[1, 2], [2, 3], [3, 0]].into_iter().enumerate() {
            let mut e = model.elements[0].clone();
            e.id = ElemId((3 + i) as u32);
            e.nodes = ends.map(NodeId).into_iter().collect();
            model.elements.push(e);
        }
        model.add_enclosed_slab_from_nodes(&[0, 1, 2, 3].map(NodeId), Default::default());
        for node in &mut model.nodes[2..4] {
            node.coord[2] += 2.;
        }

        model
            .stories
            .push(Story::new(StoryId(0), "基部".into(), Some(0.0), Some(0.0)));
        model.stories.push(Story {
            standard_floor_load: Some(StandardFloorLoad {
                frame: 0.006,
                ..Default::default()
            }),
            ..Story::new(StoryId(1), "1F".into(), Some(3000.0), Some(0.0))
        });

        let loads = perimeter_beam_loads(&model, Some(LoadPurpose::Frame)).unwrap();
        assert_eq!(loads.len(), 1);
        assert_eq!(loads[0].elem, ElemId(0));
        assert!(matches!(
            loads[0].target,
            LoadTarget::Span {
                nodes: [NodeId(0), NodeId(1)],
                t: [0.0, 1.0]
            }
        ));
        assert!(matches!(loads[0].shape, LoadShape::Uniform { w } if (w - 1.8).abs() < 1e-12));
        check_partial_replacement(model.clone());
        let mut other = model.elements[1].clone();
        other.id = ElemId(6);
        other.section = Some(SectionId(0));
        model.elements.push(other);
        let with_other = perimeter_beam_loads(&model, Some(LoadPurpose::Frame)).unwrap();
        assert!(matches!(with_other[0].shape, LoadShape::Uniform { w } if (w - 1.8).abs() < 1e-12));
        for section in [None, Some(SectionId(0))] {
            model.elements[1].section = section;
            let before = model.clone();
            assert!(perimeter_beam_loads(&model, None).unwrap().is_empty());
            let reason = perimeter_beam_loads(&model, Some(LoadPurpose::Frame)).unwrap_err();
            assert!(
                reason.contains("支持部材 0") && reason.contains("柱用途"),
                "{reason}"
            );
            assert!(model.eq_ignoring_dofmap(&before));
        }
        model.elements.pop();
        model.elements[1].section = Some(SectionId(1));
        model.elements[0].section = Some(SectionId(1));
        let before = model.clone();
        assert_eq!(
            sepika_core::model::perimeter_slabs(&model).unwrap().len(),
            1
        );
        assert!(perimeter_beam_loads(&model, None).unwrap().is_empty());
        let reason = perimeter_beam_loads(&model, Some(LoadPurpose::Frame)).unwrap_err();
        assert!(
            reason.contains("外周スラブ")
                && reason.contains("支持部材 0")
                && reason.contains("大梁"),
            "{reason}"
        );
        assert!(model.eq_ignoring_dofmap(&before));
        model.stories[1].standard_floor_load = None;
        assert!(perimeter_beam_loads(&model, Some(LoadPurpose::Frame))
            .unwrap()
            .is_empty());
    }
}
