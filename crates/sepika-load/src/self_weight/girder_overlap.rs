use std::collections::HashMap;

use sepika_core::ids::{ElemId, SlabId};
use sepika_core::model::{
    BeamPlacement, ElementData, FrameSectionUse, MaterialCategory, MemberLoadKind, Model,
    PlateAssignment, SecondaryMember, SecondaryMemberKind, SupportMemberId,
};
use sepika_core::section_shape::SectionShape;

/// 矩形RC大梁の自重内訳 `[N]`。仕上げ・付加重量・嵩上げは含まない。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct GirderSelfWeightBreakdown {
    pub element: ElemId,
    pub body_weight_n: f64,
    pub slab_overlap_weight_n: f64,
}

/// 大梁の実配置と囲まれた床板から自重内訳を算定する。適用外は None、不明・不正入力はエラー。
pub fn girder_self_weight_breakdown(
    model: &Model,
    elem: &ElementData,
) -> Result<Option<GirderSelfWeightBreakdown>, String> {
    if !elem.kind.is_weight_frame() {
        return Ok(None);
    }
    let sec = model
        .element_section(elem)
        .ok_or_else(|| format!("線材 {}: 自重の断面を解決できません", elem.id.0))?;
    if sec.frame_use != Some(FrameSectionUse::Girder) {
        return Ok(None);
    }
    let (b, d) = match sec.shape {
        Some(SectionShape::RcBeamRect { b, d, .. }) => (b, d),
        _ => return Ok(None),
    };
    let fail = |reason: &str| format!("大梁 {} の床板重複控除: {reason}", elem.id.0);
    if ![b, d].iter().all(|v| v.is_finite() && *v > 0.0) {
        return Err(fail("実断面の幅・せいは有限な正値が必要です"));
    }
    let mat = model
        .element_material(elem)
        .ok_or_else(|| fail("材料を解決できません"))?;
    if mat.category != MaterialCategory::Concrete
        || mat.fc.is_none_or(|fc| !fc.is_finite() || fc <= 0.0)
    {
        return Err(fail("RCのコンクリート材料を解決できません"));
    }
    mat.validate_design_self_weight(&format!("大梁 {}", elem.id.0), "床板重複控除")?;
    let beam = model.calculation_beam_placement(SupportMemberId::Primary(elem.id))?;
    let len = sepika_core::geom::vec3::dist(beam.actual_ends[0], beam.actual_ends[1]);
    let interval = sepika_core::face_distance::girder_self_weight_interval(model, elem)?;
    let overlap_volume_mm3 = overlaps(model, &beam, b, d, len, interval)?
        .iter()
        .map(|part| (part.area[0] + part.area[1]) * 0.5 * (part.range[1] - part.range[0]))
        .sum::<f64>();
    let body_volume_mm3 = b * d * (interval[1] - interval[0]);
    if ![body_volume_mm3, overlap_volume_mm3]
        .iter()
        .all(|v| v.is_finite())
        || body_volume_mm3 <= 0.0
        || overlap_volume_mm3 < 0.0
        || overlap_volume_mm3 > body_volume_mm3
    {
        return Err(fail(
            "体積が非有限、非正、または控除体積が梁本体を超えています",
        ));
    }
    let unit_weight = mat.design_unit_weight_n_per_mm3();
    if !unit_weight.is_finite() || unit_weight < 0.0 {
        return Err(fail("設計単位重量が非有限または負です"));
    }
    let result = GirderSelfWeightBreakdown {
        element: elem.id,
        body_weight_n: body_volume_mm3 * unit_weight,
        slab_overlap_weight_n: overlap_volume_mm3 * unit_weight,
    };
    if ![result.body_weight_n, result.slab_overlap_weight_n]
        .iter()
        .all(|v| v.is_finite())
    {
        return Err(fail("重量が非有限です"));
    }
    Ok(Some(result))
}

struct Overlap {
    range: [f64; 2],
    area: [f64; 2],
}

fn overlaps(
    model: &Model,
    beam: &BeamPlacement,
    b: f64,
    d: f64,
    len: f64,
    interval: [f64; 2],
) -> Result<Vec<Overlap>, String> {
    let fail = |reason: &str| match beam.member {
        SupportMemberId::Primary(id) => format!("大梁 {} の床板重複控除: {reason}", id.0),
        SupportMemberId::Secondary(id) => format!("小梁 {} の床板重複控除: {reason}", id.0),
    };
    let plan_ratio = beam.axes[0][0].hypot(beam.axes[0][1]);
    if !plan_ratio.is_finite() || plan_ratio <= 0.0 {
        return Err(fail("水平投影材軸を解決できません"));
    }
    let mut sides: [HashMap<SlabId, Vec<[f64; 2]>>; 2] = Default::default();
    for region in &model.floor_assignment_regions.regions {
        let edges: Vec<_> = region
            .boundary
            .iter()
            .filter(|e| e.support == beam.member)
            .collect();
        if edges.is_empty() {
            continue;
        }
        let id = match region.assignment {
            PlateAssignment::NoPlate => continue,
            PlateAssignment::Unset => {
                return Err(fail(&format!("床板割当領域 {:?} が未設定です", region.id)))
            }
            PlateAssignment::Plate(id) => id,
        };
        let slab = model
            .slab(id)
            .ok_or_else(|| fail(&format!("床板 {} の参照先がありません", id.0)))?;
        let placement = model.resolved_slab_placement(id)?;
        if placement.support_boundary != region.boundary {
            return Err(fail(&format!("床板 {} の割当境界が矛盾しています", id.0)));
        }
        let pts = &placement.top_boundary;
        let winding: f64 = pts
            .iter()
            .enumerate()
            .map(|(i, p)| {
                let q = pts[(i + 1) % pts.len()];
                p[0] * q[1] - q[0] * p[1]
            })
            .sum();
        if !winding.is_finite() || winding == 0.0 {
            return Err(fail(&format!("床板 {} の平面方向が不正です", id.0)));
        }
        if model.slab_plate_material(slab).is_none() {
            return Err(fail(&format!("床板 {} の材料を解決できません", id.0)));
        }
        for edge in edges {
            if !edge
                .span
                .iter()
                .all(|t| t.is_finite() && (0.0..=1.0).contains(t))
                || edge.span[0] == edge.span[1]
            {
                return Err(fail(&format!("床板 {} の支持区間が不正です", id.0)));
            }
            let lo = edge.span[0].min(edge.span[1]) * len;
            let hi = edge.span[0].max(edge.span[1]) * len;
            if hi <= interval[0] || lo >= interval[1] {
                continue;
            }
            let side = usize::from((edge.span[1] - edge.span[0]) * winding < 0.0);
            sides[side]
                .entry(id)
                .or_default()
                .push([lo.max(interval[0]), hi.min(interval[1])]);
        }
    }
    let mut cuts = interval.to_vec();
    for side in &mut sides {
        for spans in side.values_mut() {
            spans.sort_by(|a, b| a[0].total_cmp(&b[0]));
            let mut merged: Vec<[f64; 2]> = Vec::new();
            for span in spans.iter().copied() {
                match merged.last_mut() {
                    Some(previous) if span[0] <= previous[1] => {
                        previous[1] = previous[1].max(span[1])
                    }
                    _ => merged.push(span),
                }
            }
            for span in &merged {
                cuts.extend_from_slice(span);
            }
            *spans = merged;
        }
    }
    cuts.sort_by(f64::total_cmp);
    cuts.dedup();
    let tilted = beam.axes[2][2].abs() > 1e-12;
    let mut segments = Vec::new();
    for span in cuts.windows(2) {
        let mut active = [None, None];
        for (side_index, side) in sides.iter().enumerate() {
            let mut ids: Vec<_> = side
                .iter()
                .filter(|(_, spans)| spans.iter().any(|s| s[0] < span[1] && span[0] < s[1]))
                .map(|(id, _)| *id)
                .collect();
            ids.sort_unstable_by_key(|id| id.0);
            match ids.as_slice() {
                [] => {}
                [id] => active[side_index] = Some(*id),
                _ => {
                    return Err(fail(&format!(
                        "同じ側の床板候補 {ids:?} が区間 {}〜{} mmで矛盾しています",
                        span[0], span[1]
                    )))
                }
            }
        }
        let occupied = active.iter().flatten().count();
        for id in active.into_iter().flatten() {
            let slab = model.resolved_slab_placement(id)?;
            let bounds = [slab.bottom_z_mm, slab.top_z_mm];
            if tilted {
                if !disjoint_vertical_bounds(beam, bounds)? {
                    return Err(fail("幅方向が水平でない矩形断面の実重複控除は未対応です"));
                }
                continue;
            }
            let width = b * plan_ratio / occupied as f64;
            for HeightSegment { range, heights } in
                overlap_heights(beam, b, d, len, [span[0], span[1]], bounds)?
            {
                segments.push(Overlap {
                    range,
                    area: heights.map(|h| width * h),
                });
            }
        }
    }
    Ok(segments)
}

pub(crate) fn secondary_design_loads(
    model: &Model,
    sm: &SecondaryMember,
    interval: [f64; 2],
    gross: f64,
) -> Result<Vec<MemberLoadKind>, String> {
    let [a, b] = interval;
    let uniform = || {
        vec![MemberLoadKind::Distributed {
            a,
            b,
            w1: gross,
            w2: gross,
        }]
    };
    let Some(sec) = sm.section.and_then(|id| model.section(id)) else {
        return Ok(uniform());
    };
    let Some(SectionShape::RcBeamRect { b: width, d, .. }) = sec.shape else {
        return Ok(uniform());
    };
    let member = SupportMemberId::Secondary(sm.id);
    if sm.kind != SecondaryMemberKind::Beam
        || !model
            .floor_assignment_regions
            .regions
            .iter()
            .any(|r| r.boundary.iter().any(|e| e.support == member))
    {
        return Ok(uniform());
    }
    let material = model
        .secondary_material(sm)
        .filter(|m| m.category == MaterialCategory::Concrete)
        .ok_or_else(|| format!("小梁 {} のRC材料が未解決です", sm.id.0))?;
    let (beam, scale) = model.slab_contact_placement(member)?;
    let len = sepika_core::geom::vec3::dist(beam.actual_ends[0], beam.actual_ends[1]);
    let mut parts = overlaps(model, &beam, width, d, len, interval.map(|x| x * scale))?;
    for part in &mut parts {
        part.range = part.range.map(|x| (x / scale).clamp(a, b));
        part.area = part.area.map(|v| v * scale);
    }
    let mut cuts = interval.to_vec();
    for part in &parts {
        cuts.extend(part.range)
    }
    cuts.sort_by(f64::total_cmp);
    cuts.dedup();
    let mut result = Vec::new();
    for pair in cuts.windows(2) {
        let [a, b] = [pair[0], pair[1]];
        let mut w = [gross; 2];
        for part in &parts {
            let [lo, hi] = part.range;
            if hi <= a || b <= lo {
                continue;
            }
            for (v, x) in w.iter_mut().zip([a, b]) {
                let area = part.area[0] + (part.area[1] - part.area[0]) * (x - lo) / (hi - lo);
                *v -= area * material.design_unit_weight_n_per_mm3();
            }
        }
        if w.iter().any(|v| !v.is_finite() || *v < -1e-10) {
            return Err(format!("小梁 {} の床板控除後の自重が不正です", sm.id.0));
        }
        let [w1, w2] = w.map(|v| v.max(0.));
        if w1 > 0. || w2 > 0. {
            result.push(MemberLoadKind::Distributed { a, b, w1, w2 });
        }
    }
    Ok(result)
}

fn disjoint_vertical_bounds(beam: &BeamPlacement, slab: [f64; 2]) -> Result<bool, String> {
    let geometry =
        sepika_core::section_shape::face_geometry::SectionGeometry::of(&beam.section_shape)?;
    let bounds = geometry.projected_range([beam.axes[1][2], beam.axes[2][2]])?;
    let bottom = beam.actual_ends[0][2].min(beam.actual_ends[1][2]) + bounds[0];
    let top = beam.actual_ends[0][2].max(beam.actual_ends[1][2]) + bounds[1];
    if ![bottom, top].iter().all(|z| z.is_finite()) {
        return Err(format!("大梁 {:?}: 高さ包絡が非有限です", beam.member));
    }
    Ok(slab[0] >= top || slab[1] <= bottom)
}

struct HeightSegment {
    range: [f64; 2],
    heights: [f64; 2],
}

fn overlap_heights(
    beam: &BeamPlacement,
    b: f64,
    d: f64,
    len: f64,
    interval: [f64; 2],
    slab: [f64; 2],
) -> Result<Vec<HeightSegment>, String> {
    let mut lines = vec![[slab[0], 0.0], [slab[1], 0.0]];
    for (axis, bounds) in
        beam.axes
            .iter()
            .zip([[0.0, len], [-d / 2.0, d / 2.0], [-b / 2.0, b / 2.0]])
    {
        if axis[2] == 0.0 {
            continue;
        }
        let slope = -(beam.axes[0][0] * axis[0] + beam.axes[0][1] * axis[1]) / axis[2];
        for bound in bounds {
            lines.push([beam.actual_ends[0][2] + bound / axis[2], slope]);
        }
    }
    if !lines.iter().flatten().all(|v| v.is_finite()) {
        return Err(format!("梁 {:?}: 実形状の交差式が非有限です", beam.member));
    }
    let mut cuts = interval.to_vec();
    for (i, a) in lines.iter().enumerate() {
        for c in &lines[..i] {
            if a[1] != c[1] {
                let s = (c[0] - a[0]) / (a[1] - c[1]);
                if s > interval[0] && s < interval[1] {
                    cuts.push(s);
                }
            }
        }
    }
    cuts.sort_by(f64::total_cmp);
    cuts.dedup();
    let height = |s: f64| -> Result<f64, String> {
        let xy = std::array::from_fn(|i| beam.actual_ends[0][i] + beam.axes[0][i] * s);
        let Some(z) = beam.vertical_range(xy)? else {
            return Ok(0.0);
        };
        Ok((z[1].min(slab[1]) - z[0].max(slab[0])).max(0.0))
    };
    let mut parts = Vec::new();
    for pair in cuts.windows(2) {
        let h = [height(pair[0])?, height(pair[1])?];
        if h[0] > 0. || h[1] > 0. {
            parts.push(HeightSegment {
                range: [pair[0], pair[1]],
                heights: h,
            })
        }
    }
    Ok(parts)
}
