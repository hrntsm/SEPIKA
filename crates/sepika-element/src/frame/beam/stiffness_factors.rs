//! スラブ協力幅・壁エレメント上下大梁による剛性の増大率算定。

use super::wall_girder::{composite_bending, matching_walls, WallGirderBending};
use super::BeamPropertyError;
use crate::transform::EndGeometry;
use sepika_core::model::{is_rc_wall, ElementKind, Model};

#[derive(Clone, Copy, Debug)]
pub(super) struct SlabFlange {
    slab: sepika_core::ids::SlabId,
    pub(super) width_mm: f64,
    pub(super) thickness_mm: f64,
}

/// 連続梁の片側のスラブ協力幅 \[mm\]。内法幅は非負、スパンは正の有限値 \[mm\]。
pub fn continuous_slab_width_mm(clear_width_mm: f64, span_mm: f64) -> f64 {
    if clear_width_mm < 0.5 * span_mm {
        (0.5 - 0.6 * clear_width_mm / span_mm) * clear_width_mm
    } else {
        0.1 * span_mm
    }
}

fn confirm_material(model: &Model, id: sepika_core::ids::SlabId, young: f64) -> Result<(), String> {
    let slab = model
        .slab(id)
        .ok_or_else(|| format!("床板 {}: 参照先がありません", id.0))?;
    let material = model.slab_plate_material(slab);
    if !material.is_some_and(|material| material.is_standard_concrete() && material.young == young)
    {
        return Err(format!(
            "床板 {}: 梁と同じヤング係数の普通コンクリートであることを確認できません",
            id.0
        ));
    }
    Ok(())
}

pub(crate) struct BeamGeometry {
    pub width_mm: f64,
    pub area_mm2: f64,
    pub centroid_mm: f64,
    pub inertia_mm4: f64,
}

pub(crate) fn end_geometry(
    model: &Model,
    beam: &sepika_core::model::ElementData,
    b_mm: f64,
    d_mm: f64,
    end: usize,
) -> Result<BeamGeometry, String> {
    use sepika_core::model::SlabAttachment;
    let Some(attachment) = model.slab_attachment(beam.id) else {
        return flanged_geometry(b_mm, d_mm, &[None; 2]);
    };
    let rigid = model.analysis_rigid_zone(beam);
    let length_mm = model.member_length(beam);
    let position = if end == 0 {
        rigid.rigid_length_i() / length_mm
    } else {
        1.0 - rigid.rigid_length_j() / length_mm
    };
    let mut sides = [None; 2];
    let young = model
        .element_material(beam)
        .ok_or("梁の材料が必要です")?
        .young;
    for (side, strips) in sides
        .iter_mut()
        .zip(rc_beam_slab_strips_at(model, beam, b_mm, d_mm, position)?)
    {
        for strip in strips {
            if (end == 0 && strip.span[1] <= position + SLAB_SPAN_TOL)
                || (end == 1 && strip.span[0] >= position - SLAB_SPAN_TOL)
            {
                continue;
            }
            if side.is_some()
                || strip.opposing_beam.is_none()
                || strip.flange_width_mm <= 0.0
                || strip.flange_width_mm > strip.physical_width_mm + SLAB_SPAN_TOL
            {
                return Err(format!(
                    "床板 {}: 梁端の対向梁と有効な協力幅を一意に確認できません",
                    strip.slab.0
                ));
            }
            confirm_material(model, strip.slab, young)?;
            *side = Some(SlabFlange {
                slab: strip.slab,
                width_mm: strip.flange_width_mm,
                thickness_mm: strip.thickness_mm,
            });
        }
    }
    let expected = match attachment {
        SlabAttachment::OneSide => 1,
        SlabAttachment::BothSides => 2,
    };
    if sides.iter().flatten().count() != expected {
        return Err("梁端の実床板とスラブ協力の取付側数が一致しません".into());
    }
    flanged_geometry(b_mm, d_mm, &sides)
}

fn flanged_inertia(b_mm: f64, d_mm: f64, sides: &[Option<SlabFlange>; 2]) -> Result<f64, String> {
    Ok(flanged_geometry(b_mm, d_mm, sides)?.inertia_mm4)
}
fn flanged_geometry(
    b_mm: f64,
    d_mm: f64,
    sides: &[Option<SlabFlange>; 2],
) -> Result<BeamGeometry, String> {
    if !b_mm.is_finite() || b_mm <= 0.0 || !d_mm.is_finite() || d_mm <= 0.0 {
        return Err("梁幅・せいは正の有限値が必要です".into());
    }
    let mut rectangles = vec![(b_mm, d_mm, d_mm / 2.0)];
    for side in sides.iter().flatten() {
        let (w, t) = (side.width_mm, side.thickness_mm);
        if !w.is_finite() || w < 0.0 || !t.is_finite() || t <= 0.0 || t > d_mm {
            return Err(format!(
                "床板 {}: 協力幅は非負の有限値、実厚は0超・梁せい以下が必要です",
                side.slab.0
            ));
        }
        rectangles.push((w, t, d_mm - t / 2.0));
    }
    let area: f64 = rectangles.iter().map(|(w, t, _)| w * t).sum();
    let centroid: f64 = rectangles.iter().map(|(w, t, z)| w * t * z).sum::<f64>() / area;
    let inertia: f64 = rectangles
        .iter()
        .map(|(w, t, z)| {
            sepika_core::section_shape::rectangle_inertia_mm4(*w, *t)
                + w * t * (z - centroid).powi(2)
        })
        .sum();
    if !inertia.is_finite() || inertia <= 0.0 {
        return Err("合成断面二次モーメントが正の有限値ではありません".into());
    }
    Ok(BeamGeometry {
        width_mm: rectangles.iter().map(|r| r.0).sum(),
        area_mm2: area,
        centroid_mm: centroid,
        inertia_mm4: inertia,
    })
}

/// 一体打ちを仮定した床板の厚さ、材料、幅を確認したRC梁全断面の強軸断面二次モーメント \[mm⁴\]。
pub fn rc_girder_gross_inertia(
    model: &Model,
    beam: &sepika_core::model::ElementData,
    width_mm: f64,
    depth_mm: f64,
) -> Result<f64, String> {
    let beam_material = model
        .element_material(beam)
        .ok_or("梁の材料を確認できません")?;
    let [left, right] = rc_beam_slab_strips(model, beam, width_mm, depth_mm)?;
    let confirmed_flange = |strips: Vec<RcBeamSlabStrip>| {
        if let Some(first) = strips.first() {
            for strip in &strips {
                if !matches!(
                    strip.opposing_beam,
                    Some(sepika_core::model::SupportMemberId::Primary(_))
                ) {
                    return Err(format!(
                        "床板 {}: 対向大梁の幅を確認できません",
                        strip.slab.0
                    ));
                }
                if strip.thickness_mm != first.thickness_mm {
                    return Err(
                        "材途中で床板厚が変化するため、実際の厚さ分布で別途照査してください".into(),
                    );
                }
                confirm_material(model, strip.slab, beam_material.young)?;
            }
        }
        average_slab_side(strips).map(|side| side.map(|side| side.flange))
    };
    flanged_inertia(
        width_mm,
        depth_mm,
        &[confirmed_flange(left)?, confirmed_flange(right)?],
    )
}

#[derive(Clone, Copy, Debug)]
pub struct RcBeamSlabStrip {
    pub slab: sepika_core::ids::SlabId,
    pub span: [f64; 2],
    pub clear_width_mm: f64,
    /// 梁側面から床版割当外周までの断面内の幅 \[mm\]。
    pub physical_width_mm: f64,
    flange_width_mm: f64,
    pub thickness_mm: f64,
    pub opposing_beam: Option<sepika_core::model::SupportMemberId>,
}

#[derive(Debug)]
struct SlabSide {
    flange: SlabFlange,
}

const SLAB_SPAN_TOL: f64 = 1e-12;

fn average_slab_side(mut strips: Vec<RcBeamSlabStrip>) -> Result<Option<SlabSide>, String> {
    if strips.is_empty() {
        return Ok(None);
    }
    strips.sort_by(|a, b| a.span[0].total_cmp(&b.span[0]));
    let first = strips[0];
    let mut cursor = 0.0;
    let mut thickness_mm = 0.0;
    let mut min_thickness_mm = first.thickness_mm;
    let mut max_thickness_mm = first.thickness_mm;
    for strip in &strips {
        if (strip.clear_width_mm - first.clear_width_mm).abs() > 1e-6
            || (strip.flange_width_mm - first.flange_width_mm).abs() > 1e-6
        {
            return Err(format!(
                "床板 {} と {}: 同じ側の内法距離・協力幅が変化しています",
                first.slab.0, strip.slab.0
            ));
        }
        if strip.span[0] < cursor - SLAB_SPAN_TOL {
            return Err(format!(
                "床板 {}: 同じ側の取付区間が重複しています",
                strip.slab.0
            ));
        }
        if strip.span[0] > cursor + SLAB_SPAN_TOL {
            return Err(format!(
                "床板 {}: 取付区間に隙間があり梁全長を覆いません",
                strip.slab.0
            ));
        }
        min_thickness_mm = min_thickness_mm.min(strip.thickness_mm);
        max_thickness_mm = max_thickness_mm.max(strip.thickness_mm);
        thickness_mm += (strip.span[1] - strip.span[0]) * strip.thickness_mm;
        cursor = strip.span[1];
    }
    if (cursor - 1.0).abs() > SLAB_SPAN_TOL {
        return Err(format!(
            "床板 {}: 取付区間が梁全長を覆いません",
            first.slab.0
        ));
    }
    let thickness_mm = thickness_mm.clamp(min_thickness_mm, max_thickness_mm);
    Ok(Some(SlabSide {
        flange: SlabFlange {
            slab: first.slab,
            width_mm: first.flange_width_mm,
            thickness_mm,
        },
    }))
}

/// 左右とも全長の取付き状態を確認できる RC 大梁だけを一括採用候補にする。
pub fn slab_attachment_candidate(
    model: &Model,
    id: sepika_core::ids::ElemId,
) -> Result<Option<sepika_core::model::SlabAttachment>, String> {
    use sepika_core::model::SlabAttachment;
    if !model.is_rc_rect_girder(id) {
        return Err("RC矩形大梁を選択してください".into());
    }
    let e = &model.elements[id.index()];
    let sec = model.element_section(e).ok_or("大梁の断面がありません")?;
    let [left, right] = rc_beam_slab_strips(model, e, sec.width, sec.depth)?;
    match (average_slab_side(left)?, average_slab_side(right)?) {
        (Some(_), Some(_)) => Ok(Some(SlabAttachment::BothSides)),
        (None, None) => Ok(None),
        _ => Ok(Some(SlabAttachment::OneSide)),
    }
}

/// 梁の左右別に、確認した床板の取付区間と幅・実厚 [mm] を返す。
/// 区間は梁実材軸全長比。対向大梁が特定できない帯の内法幅は剛性算定用の仮定値。
pub fn rc_beam_slab_strips(
    model: &Model,
    data: &sepika_core::model::ElementData,
    b_mm: f64,
    d_mm: f64,
) -> Result<[Vec<RcBeamSlabStrip>; 2], String> {
    rc_beam_slab_strips_in(model, data, b_mm, d_mm, None)
}

/// 梁実材軸全長比 `position` の断面に達する左右の床板帯を返す。
/// 区間境界では両側の帯を返すため、断面の切断側は呼出側が選ぶ。
pub fn rc_beam_slab_strips_at(
    model: &Model,
    data: &sepika_core::model::ElementData,
    b_mm: f64,
    d_mm: f64,
    position: f64,
) -> Result<[Vec<RcBeamSlabStrip>; 2], String> {
    if !position.is_finite() || !(0.0..=1.0).contains(&position) {
        return Err("床板の検定断面位置は0〜1の有限値が必要です".into());
    }
    rc_beam_slab_strips_in(model, data, b_mm, d_mm, Some(position))
}

fn rc_beam_slab_strips_in(
    model: &Model,
    data: &sepika_core::model::ElementData,
    b_mm: f64,
    d_mm: f64,
    position: Option<f64>,
) -> Result<[Vec<RcBeamSlabStrip>; 2], String> {
    use sepika_core::model::{PlateAssignment, SupportMemberId};
    let support = SupportMemberId::Primary(data.id);
    let at_section = |span: [f64; 2]| {
        position.is_none_or(|xi| {
            let [lo, hi] = [span[0].min(span[1]), span[0].max(span[1])];
            xi >= lo - SLAB_SPAN_TOL && xi <= hi + SLAB_SPAN_TOL
        })
    };
    let mut candidates = std::collections::HashSet::new();
    let mut no_plate_regions = Vec::new();
    for region in &model.floor_assignment_regions.regions {
        if !region
            .boundary
            .iter()
            .any(|edge| edge.support == support && at_section(edge.span))
        {
            continue;
        }
        match region.assignment {
            PlateAssignment::NoPlate => {
                no_plate_regions.push(region);
                continue;
            }
            PlateAssignment::Unset => {
                return Err(format!("床板割当領域 {}: 床板が未設定です", region.id.0))
            }
            PlateAssignment::Plate(id) => {
                if model
                    .floor_assignment_regions
                    .regions
                    .iter()
                    .filter(|r| r.assignment == PlateAssignment::Plate(id))
                    .count()
                    != 1
                {
                    return Err(format!("床板 {}: 割当領域が重複しています", id.0));
                }
                candidates.insert(id);
            }
        }
    }
    for &id in &candidates {
        model
            .slab(id)
            .ok_or_else(|| format!("床板 {}: 参照先がありません", id.0))?;
    }
    if position.is_none() {
        for region in &model.floor_regions {
            if data.nodes.iter().all(|n| region.boundary.contains(n)) {
                for &id in &region.slab_ids {
                    model
                        .slab(id)
                        .ok_or_else(|| format!("床板 {}: 参照先がありません", id.0))?;
                    if model.slab_assignment_region(id).is_none() {
                        return Err(format!("床板 {}: 支持する割当領域がありません", id.0));
                    }
                }
            }
        }
    }
    let mut strips = [Vec::new(), Vec::new()];
    if candidates.is_empty() {
        return Ok(strips);
    }
    let placement = model.calculation_beam_placement(support)?;
    let [p0, p1] = placement.actual_ends;
    let dx = p1[0] - p0[0];
    let dy = p1[1] - p0[1];
    let length_mm = dx.hypot(dy);
    let tol = 1e-6;
    if length_mm <= tol || (p1[2] - p0[2]).abs() > tol || placement.axes[1][2].abs() < 1.0 - 1e-9 {
        return Err("水平・上端高さ一定の梁断面を確認できません".into());
    }
    let signed_dist = |p: [f64; 3]| (-(p[0] - p0[0]) * dy + (p[1] - p0[1]) * dx) / length_mm;
    for id in candidates {
        let floor = model.resolved_slab_placement(id)?;
        let edges: Vec<_> = floor
            .support_boundary
            .iter()
            .filter(|e| e.support == support)
            .collect();
        if edges.len() != 1
            || edges[0]
                .span
                .iter()
                .any(|v| !v.is_finite() || !(0.0..=1.0).contains(v))
        {
            return Err(format!("床板 {}: 支持取付区間が不正です", id.0));
        }
        let span = [
            edges[0].span[0].min(edges[0].span[1]),
            edges[0].span[0].max(edges[0].span[1]),
        ];
        if span[1] <= span[0] {
            return Err(format!("床板 {}: 取付区間長は正値が必要です", id.0));
        }
        if !floor.thickness_mm.is_finite() || floor.thickness_mm <= 0.0 || floor.thickness_mm > d_mm
        {
            return Err(format!(
                "床板 {}: 実厚は正の有限値で梁せい以下が必要です",
                id.0
            ));
        }
        if (floor.top_z_mm - (p0[2] + d_mm / 2.0)).abs() > tol {
            return Err(format!("床板 {}: 床上面が梁上端と一致しません", id.0));
        }
        let distances: Vec<_> = floor.top_boundary.iter().map(|&p| signed_dist(p)).collect();
        if distances.iter().any(|v| !v.is_finite()) {
            return Err(format!("床板 {}: 梁からの距離が非有限です", id.0));
        }
        let positive = distances.iter().copied().fold(0.0_f64, f64::max);
        let negative = distances.iter().copied().fold(0.0_f64, f64::min);
        if positive > tol && negative < -tol || positive <= tol && negative >= -tol {
            return Err(format!("床板 {}: 梁の片側の床範囲を確認できません", id.0));
        }
        let (side, sign, distance) = if positive > tol {
            (0, 1.0, positive)
        } else {
            (1, -1.0, -negative)
        };
        if floor.top_boundary.len() != 4
            || floor.top_boundary.iter().any(|p| {
                let x = ((p[0] - p0[0]) * dx + (p[1] - p0[1]) * dy) / length_mm;
                let y = signed_dist(*p) * sign;
                ((x - span[0] * length_mm).abs() > tol && (x - span[1] * length_mm).abs() > tol)
                    || (y.abs() > tol && (y - distance).abs() > tol)
            })
        {
            return Err(format!(
                "床板 {}: 取付区間で一定幅の矩形床範囲を確認できません",
                id.0
            ));
        }

        let mut far_width_mm = b_mm;
        let mut opposing_beam = None;
        for edge in &floor.support_boundary {
            if edge.support == support {
                continue;
            }
            let Some((a, z)) = model.support_member_axis(edge.support) else {
                continue;
            };
            if [a, z]
                .iter()
                .any(|&p| (signed_dist(p) * sign - distance).abs() > tol)
            {
                continue;
            }
            let section = match edge.support {
                SupportMemberId::Primary(id) => {
                    let Some(e) = model.element(id) else { continue };
                    if e.kind != ElementKind::Beam
                        || e.nodes.len() != 2
                        || e.end_offsets_mm.iter().any(|&[x, y, _]| x != 0. || y != 0.)
                    {
                        continue;
                    }
                    model.element_section(e)
                }
                SupportMemberId::Secondary(id) => {
                    let Some(sm) = model.secondary_member(id) else {
                        continue;
                    };
                    if sm.kind != sepika_core::model::SecondaryMemberKind::Beam {
                        continue;
                    }
                    sm.section.and_then(|id| model.section(id))
                }
            };
            if opposing_beam.replace(edge.support).is_some() {
                return Err(format!("床板 {}: 対向梁が重複しています", id.0));
            }
            far_width_mm = section.ok_or("対向梁の断面がありません")?.width;
        }
        if !far_width_mm.is_finite() || far_width_mm <= 0.0 {
            return Err(format!("床板 {}: 対向梁幅が不正です", id.0));
        }
        let raw_a_mm = distance - b_mm / 2.0 - far_width_mm / 2.0;
        if !raw_a_mm.is_finite() {
            return Err(format!("床板 {}: 内法距離が非有限です", id.0));
        }
        let a_mm = raw_a_mm.max(0.0);
        let ba_mm = continuous_slab_width_mm(a_mm, length_mm);
        strips[side].push(RcBeamSlabStrip {
            slab: id,
            span,
            clear_width_mm: a_mm,
            physical_width_mm: (distance - b_mm / 2.0).max(0.0),
            flange_width_mm: ba_mm,
            thickness_mm: floor.thickness_mm,
            opposing_beam,
        });
    }
    for region in no_plate_regions {
        let points = model
            .assignment_region_boundary_coords(&region.boundary)
            .ok_or_else(|| format!("床板割当領域 {}: 版なしの支持境界が未解決です", region.id.0))?;
        if !points.iter().flatten().all(|v| v.is_finite()) {
            return Err(format!(
                "床板割当領域 {}: 版なしの支持境界が非有限です",
                region.id.0
            ));
        }
        let positive = points.iter().any(|&p| signed_dist(p) > tol);
        let negative = points.iter().any(|&p| signed_dist(p) < -tol);
        for (side, exists) in [positive, negative].into_iter().enumerate() {
            let overlap = |plate: &RcBeamSlabStrip| {
                if position.is_none() {
                    return true;
                }
                region.boundary.iter().any(|edge| {
                    if edge.support != support || !at_section(edge.span) {
                        return false;
                    }
                    let [lo, hi] = [
                        edge.span[0].min(edge.span[1]),
                        edge.span[0].max(edge.span[1]),
                    ];
                    hi.min(plate.span[1]) - lo.max(plate.span[0]) > SLAB_SPAN_TOL
                })
            };
            if let (true, Some(strip)) = (exists, strips[side].iter().find(|plate| overlap(plate)))
            {
                return Err(format!(
                    "床板 {} と床板割当領域 {}: 同じ側で床板ありとNoPlateが混在しています",
                    strip.slab.0, region.id.0
                ));
            }
        }
    }
    Ok(strips)
}

/// 壁エレメントモデルの上下大梁の剛性倍率。
pub const WALL_GIRDER_STIFF_FACTOR: f64 = 100.0;

/// 部材の剛性算定で断面性能へ乗じられる割増し率の内訳。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StiffnessBreakdown {
    /// 強軸曲げ剛性の増大率。対象外は 1.0。
    pub slab: f64,
    /// 上下大梁の従来倍率（対象外は 1.0）。一体断面を使う面内曲げには適用しない。
    pub wall_girder: f64,
    /// RC耐震壁の上下梁に用いる一体断面の面内曲げ。
    pub wall_composite: Option<WallGirderBending>,
}

impl Default for StiffnessBreakdown {
    fn default() -> Self {
        Self {
            slab: 1.0,
            wall_girder: 1.0,
            wall_composite: None,
        }
    }
}

/// 断面・材料が確定した状態で割増し率を求める。
pub(super) fn breakdown_with(
    model: &Model,
    data: &sepika_core::model::ElementData,
    sec: &sepika_core::model::Section,
    geom: EndGeometry,
) -> Result<StiffnessBreakdown, BeamPropertyError> {
    let slab = model.girder_slab(data.id).factor();
    let mut walls = matching_walls(model, geom.nodes)
        .filter(|_| data.kind == ElementKind::Beam)
        .peekable();
    let wall_girder =
        if sepika_core::geom::is_horizontal_member(geom.coords) && walls.peek().is_some() {
            WALL_GIRDER_STIFF_FACTOR
        } else {
            1.0
        };
    let wall_composite =
        composite_bending(data, model, sec, slab, walls).map_err(BeamPropertyError::WallSupport)?;
    Ok(StiffnessBreakdown {
        slab,
        wall_girder,
        wall_composite,
    })
}

/// 部材の剛性算定で適用される割増し率を、モデルと要素データから求める。
pub fn stiffness_breakdown(
    model: &Model,
    data: &sepika_core::model::ElementData,
) -> Result<StiffnessBreakdown, String> {
    if data.nodes.len() < 2 {
        return Ok(StiffnessBreakdown::default());
    }
    let (Some(sec), Some(_)) = (
        data.section.and_then(|sid| model.sections.get(sid.index())),
        model.element_material(data),
    ) else {
        return Ok(StiffnessBreakdown::default());
    };
    let geom = EndGeometry::try_of_element(data, model)?;
    breakdown_with(model, data, sec, geom).map_err(String::from)
}

/// 耐震壁の上下辺を構成する弾性梁かを返す。
pub fn is_elastic_wall_girder(model: &Model, data: &sepika_core::model::ElementData) -> bool {
    let [i, j] = data.nodes.as_slice() else {
        return false;
    };
    data.kind == ElementKind::Beam
        && matching_walls(model, [*i, *j]).any(|(wall, _, _)| {
            is_rc_wall(wall, model)
                || EndGeometry::try_of_element(data, model)
                    .is_ok_and(|geom| sepika_core::geom::is_horizontal_member(geom.coords))
        })
}

pub(super) fn validate_rc_concrete_material(
    shape: &sepika_core::section_shape::SectionShape,
    mat: &sepika_core::model::Material,
) -> Result<(), String> {
    use sepika_core::section_shape::SectionShape;
    if matches!(
        shape,
        SectionShape::RcBeamRect { .. }
            | SectionShape::RcColumnRect { .. }
            | SectionShape::RcColumnCircle { .. }
    ) && !mat.fc.is_some_and(|fc| fc.is_finite() && fc > 0.0)
    {
        return Err("RC 断面のコンクリート Fc が未設定または不正です".into());
    }
    Ok(())
}

#[cfg(test)]
mod slab_geometry_tests {
    use super::*;
    use sepika_core::ids::SlabId;

    #[test]
    fn continuous_slab_width_reaches_its_limit_at_half_the_span() {
        for (clear, expected) in [
            (0.0, 0.0),
            (1000.0, 350.0),
            (2000.0, 400.0),
            (2500.0, 400.0),
        ] {
            assert!((super::continuous_slab_width_mm(clear, 4000.0) - expected).abs() < 1e-10);
        }
    }

    #[test]
    fn unequal_flange_rectangles_and_exchange_match_independent_inertia() {
        let sides = [
            Some(SlabFlange {
                slab: SlabId(0),
                width_mm: 500.0,
                thickness_mm: 150.0,
            }),
            Some(SlabFlange {
                slab: SlabId(1),
                width_mm: 700.0,
                thickness_mm: 200.0,
            }),
        ];
        for s in [sides, [sides[1], sides[0]]] {
            let inertia = flanged_inertia(300.0, 600.0, &s).unwrap();
            assert!((inertia - 10306025843.881857).abs() < 1e-5);
            assert!((inertia / 5400000000.0 - 1.908523304422566).abs() < 1e-12);
        }
    }

    #[test]
    fn invalid_beam_and_flange_dimensions_are_rejected() {
        for b in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            assert!(flanged_inertia(b, 600.0, &[None; 2]).is_err());
        }
        for d in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            assert!(flanged_inertia(300.0, d, &[None; 2]).is_err());
        }
        for width_mm in [-1.0, f64::NAN, f64::INFINITY] {
            assert!(flanged_inertia(
                300.0,
                600.0,
                &[
                    Some(SlabFlange {
                        slab: SlabId(7),
                        width_mm,
                        thickness_mm: 150.0
                    }),
                    None
                ]
            )
            .unwrap_err()
            .contains("床板 7"));
        }
    }
}

#[cfg(test)]
mod averaged_thickness_safety_tests {
    use super::*;
    use sepika_core::ids::SlabId;

    #[test]
    fn side_mean_uses_support_length() {
        let strip = |id, span, t| RcBeamSlabStrip {
            slab: SlabId(id),
            span,
            clear_width_mm: 1000.0,
            physical_width_mm: 1200.0,
            flange_width_mm: 440.0,
            thickness_mm: t,
            opposing_beam: None,
        };
        let side = average_slab_side(vec![
            strip(1, [0.25, 1.0], 175.0),
            strip(0, [0.0, 0.25], 75.0),
        ])
        .unwrap()
        .unwrap();
        assert_eq!(side.flange.thickness_mm, 150.0);

        assert_eq!(side.flange.width_mm, 440.0);
    }

    #[test]
    fn averaged_thickness_respects_individual_bounds_after_irregular_subdivision() {
        let cuts = [
            0.0,
            0.03594368436477102,
            0.12801457150946305,
            0.1641040381680997,
            0.4990074320535617,
            0.7196274623713395,
            0.7253355430923399,
            0.8950370003028528,
            0.9377616430020911,
            0.9949256330202171,
            1.0,
        ];
        for first_thickness_mm in [600.0, 600.0_f64.next_down()] {
            let strips = cuts
                .windows(2)
                .enumerate()
                .map(|(i, s)| RcBeamSlabStrip {
                    slab: SlabId(i as u32),
                    span: [s[0], s[1]],
                    clear_width_mm: 1000.0,
                    physical_width_mm: 1200.0,
                    flange_width_mm: 440.0,
                    thickness_mm: if i == 0 { first_thickness_mm } else { 600.0 },
                    opposing_beam: None,
                })
                .collect();
            let side = average_slab_side(strips).unwrap().unwrap();
            assert_eq!(side.flange.thickness_mm, 600.0);
            assert!(flanged_inertia(300.0, 600.0, &[Some(side.flange), None]).is_ok());
        }
    }

    #[test]
    fn mean_thickness_can_overestimate_stiffness_and_underestimate_constant_moment_rotation() {
        let section = |t| {
            flanged_inertia(
                300.0,
                600.0,
                &[
                    Some(SlabFlange {
                        slab: SlabId(0),
                        width_mm: 1200.0,
                        thickness_mm: t,
                    }),
                    None,
                ],
            )
            .unwrap()
        };
        let average = section(150.0);
        let thin = section(50.0);
        let thick = section(250.0);
        assert!((average - 10293750000.0).abs() < 1e-5);
        assert!((thin - 8815625000.0).abs() < 1e-5);
        assert!((thick - 10407812500.0).abs() < 1e-5);
        let equivalent = 1.0 / (0.5 / thin + 0.5 / thick);
        assert!((equivalent - 9545782024.709421).abs() < 1e-5);
        assert!(average > equivalent);
        assert!(1.0 / average < 1.0 / equivalent);
    }
}
