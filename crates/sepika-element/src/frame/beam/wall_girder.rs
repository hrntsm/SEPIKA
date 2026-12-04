use super::stiffness_factors::SlabFlange;
use crate::transform::LocalFrame;
use sepika_core::geom::vec3::{add, cross, dot, scale, sub, unit};
use sepika_core::ids::NodeId;
use sepika_core::model::{
    is_rc_wall, wall_element_geometry, wall_is_seismic, ElementData, ElementKind, Model, Section,
    WallElementGeometry,
};
use sepika_core::section_shape::SectionShape;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WallGirderMomentAxis {
    /// 断面座標の強軸 Iy（梁要素の局所 z 軸）。
    SectionY,
    /// 断面座標の弱軸 Iz（梁要素の局所 y 軸）。
    SectionZ,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WallGirderBending {
    pub axis: WallGirderMomentAxis,
    /// 梁のヤング係数を基準に換算した面内曲げ用 I [mm⁴]。
    pub inertia_mm4: f64,
    pub(crate) area_mm2: f64,
    /// 梁芯を原点として、上向きを正に取った換算断面の図心距離 [mm]。
    pub(crate) centroid_mm: f64,
}

pub(super) fn matching_walls(
    model: &Model,
    nodes: [NodeId; 2],
) -> impl Iterator<Item = (&ElementData, WallElementGeometry, bool)> {
    model.elements.iter().filter_map(move |wall| {
        if wall.kind != ElementKind::Wall || !nodes.iter().all(|node| wall.nodes.contains(node)) {
            return None;
        }
        let geom = wall_element_geometry(wall, model)?;
        let at_bottom = same_edge(geom.bottom, nodes);
        (at_bottom || same_edge(geom.top, nodes))
            .then(|| wall_is_seismic(wall, model))
            .filter(|&is_seismic| is_seismic)
            .map(|_| (wall, geom, at_bottom))
    })
}

fn same_edge(a: [NodeId; 2], b: [NodeId; 2]) -> bool {
    a == b || a == [b[1], b[0]]
}

#[derive(Clone, Copy)]
struct SectionPart {
    area_mm2: f64,
    centroid_mm: f64,
    inertia_mm4: f64,
}

impl SectionPart {
    fn rectangular(width_mm: f64, depth_mm: f64, centroid_mm: f64, e_ratio: f64) -> Self {
        let area_mm2 = width_mm * depth_mm * e_ratio;
        Self {
            area_mm2,
            centroid_mm,
            inertia_mm4: area_mm2 * depth_mm.powi(2) / 12.0,
        }
    }
}

pub(super) fn composite_bending<'a>(
    data: &ElementData,
    model: &Model,
    beam_section: &Section,
    flanges: &[Option<SlabFlange>; 2],
    walls: impl Iterator<Item = (&'a ElementData, WallElementGeometry, bool)>,
) -> Result<Option<WallGirderBending>, String> {
    let mut walls = walls
        .filter(|(wall, _, _)| is_rc_wall(wall, model))
        .peekable();
    if walls.peek().is_none() {
        return Ok(None);
    }

    let error = |reason: &str| format!("部材 ID {} の壁上下梁の面内曲げ剛性: {reason}", data.id.0);
    let beam_young = model
        .element_material(data)
        .ok_or_else(|| error("梁の主材料が未指定です"))?
        .young;
    if !beam_young.is_finite() || beam_young <= 0.0 {
        return Err(error("梁のヤング係数 E は正の有限値が必要です"));
    }
    let [i, j] = data.nodes.as_slice() else {
        return Err(error("二節点の梁が必要です"));
    };
    let i = model.node(*i).ok_or_else(|| error("i端節点がありません"))?;
    let j = model.node(*j).ok_or_else(|| error("j端節点がありません"))?;
    let beam_axes =
        LocalFrame::from_nodes(i.coord, j.coord, data.local_axis.ref_vector).map_err(error)?;
    let mut parts = Vec::with_capacity(5);
    let mut used_axis = None;
    let mut used_sides = [false; 2];
    for (wall, geom, at_bottom) in walls {
        let wall_error = |reason: &str| error(&format!("壁 ID {}: {reason}", wall.id.0));
        let wall_section = model
            .element_section(wall)
            .ok_or_else(|| wall_error("壁断面が未指定です"))?;
        let thickness_mm = match wall_section.shape {
            Some(SectionShape::RcWall { thickness, .. }) => thickness,
            _ => wall_section.thickness.unwrap_or(wall_section.width),
        };
        let wall_young = model
            .element_material(wall)
            .ok_or_else(|| wall_error("壁の主材料が未指定です"))?
            .young;
        if ![thickness_mm, wall_young]
            .iter()
            .all(|n| n.is_finite() && *n > 0.0)
        {
            return Err(wall_error("壁厚とヤング係数 E は正の有限値が必要です"));
        }
        let direction = unit(sub(geom.top_center, geom.bottom_center))
            .ok_or_else(|| wall_error("壁の上下辺間の方向を解決できません"))?;
        let wall_normal = unit(cross(geom.ex_bottom, direction))
            .ok_or_else(|| wall_error("壁面を確定できません"))?;
        let [top_a, top_b] = geom.top.map(|node| model.nodes[node.index()].coord);
        if dot(sub(top_b, top_a), wall_normal).abs() > 1e-9 * geom.lw_top {
            return Err(wall_error("壁の上下辺が同一平面に属していません"));
        }
        let depth_y = dot(direction, beam_axes.rot[1]);
        let depth_z = dot(direction, beam_axes.rot[2]);
        let tolerance = 1e-9 * depth_y.hypot(depth_z);
        let (axis, depth_axis) = if depth_y.abs() > tolerance && depth_z.abs() <= tolerance {
            (WallGirderMomentAxis::SectionY, beam_axes.rot[1])
        } else if depth_z.abs() > tolerance && depth_y.abs() <= tolerance {
            (WallGirderMomentAxis::SectionZ, beam_axes.rot[2])
        } else {
            return Err(wall_error(
                "壁面内曲げの軸を梁断面の主軸に一致させてください",
            ));
        };
        if used_axis.is_some_and(|used| used != axis) {
            return Err(wall_error("同じ梁に取付く耐震壁の面内曲げ軸が一致しません"));
        }
        used_axis = Some(axis);

        let (edge, own_center, opposite_center, toward_wall) = if at_bottom {
            (geom.top, geom.bottom_center, geom.top_center, direction)
        } else {
            (
                geom.bottom,
                geom.top_center,
                geom.bottom_center,
                scale(direction, -1.0),
            )
        };
        let mut opposite = model.elements.iter().filter(|member| {
            member.kind == ElementKind::Beam
                && member.nodes.len() == 2
                && same_edge([member.nodes[0], member.nodes[1]], edge)
        });
        let opposite = opposite
            .next()
            .filter(|_| opposite.next().is_none())
            .ok_or_else(|| wall_error("壁の反対側の大梁を一意に解決できません"))?;
        let inner_range = |member, origin| {
            model
                .primary_frame_nominal_section_line_range_mm(member, origin, toward_wall)
                .map_err(|reason| wall_error(&reason))?
                .ok_or_else(|| wall_error("壁板に接する大梁フェースを解決できません"))
        };
        let own_range = inner_range(data, own_center)?;
        let opposite_range = inner_range(opposite, opposite_center)?;
        let face = add(own_center, scale(toward_wall, own_range[1]));
        let far_face = add(opposite_center, scale(toward_wall, opposite_range[0]));
        let projection = dot(toward_wall, depth_axis);
        let side = usize::from(projection > 0.0);
        if used_sides[side] {
            return Err(wall_error("梁の同じ側に耐震壁の候補が重複しています"));
        }
        used_sides[side] = true;
        let height_mm = dot(sub(far_face, face), depth_axis) * projection.signum() / 2.0;
        if !height_mm.is_finite() || height_mm <= 0.0 {
            return Err(wall_error(
                "上下梁フェース間の内法高さは正の有限値が必要です",
            ));
        }
        let centroid_mm = own_range[1] * projection + projection.signum() * height_mm / 2.0;
        parts.push(SectionPart::rectangular(
            thickness_mm,
            height_mm,
            centroid_mm,
            wall_young / beam_young,
        ));
    }
    let axis = used_axis.expect("少なくとも一枚のRC耐震壁");
    let beam_inertia = match axis {
        WallGirderMomentAxis::SectionY => beam_section.iy,
        WallGirderMomentAxis::SectionZ => beam_section.iz,
    };
    parts.push(SectionPart {
        area_mm2: beam_section.area,
        centroid_mm: 0.0,
        inertia_mm4: beam_inertia,
    });
    if axis == WallGirderMomentAxis::SectionY {
        let direction = beam_axes.rot[1][2].signum();
        for flange in flanges.iter().flatten() {
            parts.push(SectionPart::rectangular(
                flange.width_mm,
                flange.thickness_mm,
                direction * (beam_section.depth - flange.thickness_mm) / 2.0,
                1.0,
            ));
        }
    }
    let area_mm2: f64 = parts.iter().map(|p| p.area_mm2).sum();
    let centroid_mm = parts
        .iter()
        .map(|p| p.area_mm2 * p.centroid_mm)
        .sum::<f64>()
        / area_mm2;
    let inertia_mm4: f64 = parts
        .iter()
        .map(|p| p.inertia_mm4 + p.area_mm2 * (p.centroid_mm - centroid_mm).powi(2))
        .sum();
    if !inertia_mm4.is_finite() || inertia_mm4 <= 0.0 {
        return Err(error(
            "換算した断面二次モーメントが正の有限値ではありません",
        ));
    }
    let depth_up_sign = match axis {
        WallGirderMomentAxis::SectionY => beam_axes.rot[1][2].signum(),
        WallGirderMomentAxis::SectionZ => beam_axes.rot[2][2].signum(),
    };
    Ok(Some(WallGirderBending {
        axis,
        inertia_mm4,
        area_mm2,
        centroid_mm: centroid_mm * depth_up_sign,
    }))
}
