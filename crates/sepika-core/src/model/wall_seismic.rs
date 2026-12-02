//! 壁エレメントの成立判定。

use super::{
    ElementData, ElementKind, FrameSectionUse, MaterialCategory, Model, MultiOpeningMode, Section,
    SupportMemberId, WallElementGeometry, WallOpening, WallPlate,
};
use crate::geom::vec3::{dot, sub};
use crate::ids::NodeId;
use crate::section_shape::SectionShape;

impl Model {
    /// 壁断面の主材料が鋼材区分かを返す。内蔵鋼材の割当は含めない。
    pub fn wall_section_uses_steel(&self, section: &Section) -> bool {
        section
            .material
            .and_then(|id| self.materials.get(id.index()))
            .is_some_and(|material| material.category == MaterialCategory::Steel)
    }

    pub(crate) fn wall_plate_uses_steel(&self, plate: &WallPlate) -> bool {
        self.wall_plate_section(plate)
            .is_some_and(|section| self.wall_section_uses_steel(section))
    }

    /// 鋼材を主材料とする壁版の ID と是正理由を返す。
    pub fn wall_plate_steel_input_issue(&self, plate: &WallPlate) -> Option<String> {
        self.wall_plate_uses_steel(plate).then(|| {
            format!(
                "鋼板壁版 ID {} は解析の対象外です。鋼板の重量は荷重として入力してください。",
                plate.id.0
            )
        })
    }

    /// 鋼材を主材料とする壁版・壁要素があれば、対象の ID を含む是正理由を返す。
    pub fn validate_wall_primary_materials(&self) -> Result<(), String> {
        let issue = self
            .wall_plates
            .iter()
            .find_map(|plate| self.wall_plate_steel_input_issue(plate))
            .or_else(|| {
                self.elements
                    .iter()
                    .find_map(|data| wall_steel_input_issue(data, self))
            });
        match issue {
            Some(issue) => Err(issue),
            None => Ok(()),
        }
    }
}

fn wall_uses_steel(data: &ElementData, model: &Model) -> bool {
    data.kind == ElementKind::Wall
        && model
            .element_material(data)
            .is_some_and(|material| material.category == MaterialCategory::Steel)
}

/// 鋼材を主材料とする壁要素の ID と是正理由を返す。
pub fn wall_steel_input_issue(data: &ElementData, model: &Model) -> Option<String> {
    wall_uses_steel(data, model).then(|| {
        format!(
            "鋼板壁 ID {} は解析の対象外です。鋼板の重量は荷重として入力してください。",
            data.id.0
        )
    })
}

/// RC壁専用形状またはコンクリート主材の壁かを返す。
pub fn is_rc_wall(data: &ElementData, model: &Model) -> bool {
    let sec_is_rc_wall = data
        .section
        .and_then(|sid| model.sections.get(sid.index()))
        .is_some_and(|s| matches!(s.shape, Some(SectionShape::RcWall { .. })));
    let mat_is_rc = model
        .element_material(data)
        .is_some_and(|m| m.category == MaterialCategory::Concrete);
    sec_is_rc_wall || mat_is_rc
}

/// 耐震壁の成立条件を判定する。開口のあるRC壁は左右の側柱と上下の大梁を要する。
/// 断面が未設定の暫定壁は、厚さと開口の判定を省略する。
pub fn wall_is_seismic(data: &ElementData, model: &Model) -> bool {
    if wall_uses_steel(data, model) {
        return false;
    }
    let Some(g) = super::wall_element_geometry(data, model) else {
        return false;
    };
    if !wall_is_framed_with(&g, model) {
        return false;
    }
    let attr = model.wall_attrs.iter().find(|w| w.elem == data.id);
    if attr.is_some_and(|a| a.slit.any()) {
        return false;
    }
    if !is_rc_wall(data, model) {
        return true;
    }
    let Some(t) = wall_thickness(data, model) else {
        return true;
    };
    if !t.is_finite() || t < 120.0 {
        return false;
    }
    attr.is_none_or(|a| {
        (a.openings.is_empty() && a.opening_area == 0.0)
            || rc_wall_opening_geometry(data, model).is_some_and(|opening| opening.r0() <= 0.4)
    })
}

/// 開口低減に用いる開口と周辺架構の寸法 [mm]。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RcWallOpeningGeometry {
    pub opening_width_mm: f64,
    pub opening_height_mm: f64,
    pub wall_length_mm: f64,
    pub wall_height_mm: f64,
}

impl RcWallOpeningGeometry {
    /// 開口周比。
    pub fn r0(self) -> f64 {
        crate::rc_wall_capacity::wall_opening_ratio_r0(
            self.opening_height_mm,
            self.opening_width_mm,
            self.wall_height_mm,
            self.wall_length_mm,
        )
    }

    /// せん断耐力の開口低減に渡す寸法 (l0, h0, h, l) [mm]。
    pub fn strength_dimensions(self) -> (f64, f64, f64, f64) {
        (
            self.opening_width_mm,
            self.opening_height_mm,
            self.wall_height_mm,
            self.wall_length_mm,
        )
    }
}

/// 開口周比・せん断剛性・許容せん断力に共通の幾何 [mm]。
/// 無開口または周辺架構・開口配置が告示の計算に適さないときは None。
pub fn rc_wall_opening_geometry(
    data: &ElementData,
    model: &Model,
) -> Option<RcWallOpeningGeometry> {
    if data.nodes.len() != 4 {
        return None;
    }
    let attr = model.wall_attrs.iter().find(|a| a.elem == data.id)?;
    let (opening_width_mm, opening_height_mm) =
        effective_opening(&attr.openings, model.multi_opening_mode)?;
    let g = super::wall_element_geometry(data, model)?;
    let plate = model
        .generated_wall_origins
        .get(&data.id)
        .and_then(|&id| model.wall_plate(id));
    let axis = |edge: [NodeId; 2], usage| {
        let mut candidates = model.elements.iter().filter(|e| {
            e.kind.is_primary_frame_support()
                && (e.nodes.as_slice() == edge || e.nodes.as_slice() == [edge[1], edge[0]])
                && model.element_section(e).and_then(|s| s.frame_use) == Some(usage)
        });
        let member = candidates.next()?;
        candidates.next().is_none().then_some(member)
    };
    let bottom = axis(g.bottom, FrameSectionUse::Girder)?;
    let top = axis(g.top, FrameSectionUse::Girder)?;
    let mut column_points = [[0.0; 3]; 2];
    let tolerance_mm = 1e-6;
    for (i, point) in column_points.iter_mut().enumerate() {
        let member = axis([g.bottom[i], g.top[i]], FrameSectionUse::Column)?;
        let a = model.node(member.nodes[0])?.coord;
        let b = model.node(member.nodes[1])?.coord;
        if member.end_offsets_mm != [[0.0; 3]; 2] || (b[0] - a[0]).hypot(b[1] - a[1]) > tolerance_mm
        {
            return None;
        }
        *point = a;
    }
    let wall_length_mm = (column_points[1][0] - column_points[0][0])
        .hypot(column_points[1][1] - column_points[0][1]);
    let lower = model
        .calculation_beam_placement(SupportMemberId::Primary(bottom.id))
        .ok()?;
    let upper = model
        .calculation_beam_placement(SupportMemberId::Primary(top.id))
        .ok()?;
    for beam in [&lower, &upper] {
        if (beam.actual_ends[0][2] - beam.actual_ends[1][2]).abs() > tolerance_mm {
            return None;
        }
    }
    let mid_xy = [g.bottom_center[0], g.bottom_center[1]];
    let lower_top_mm = lower.vertical_range(mid_xy).ok()??[1];
    let upper_range = upper.vertical_range(mid_xy).ok()??;
    let wall_height_mm = if plate.is_some_and(|p| p.opening_height_uses_beam_tops) {
        upper_range[1] - lower_top_mm
    } else {
        upper.actual_ends[0][2] - lower.actual_ends[0][2]
    };
    let bottom_z_mm = g.bottom_center[2];
    let wall_top_z_mm = g.top_center[2];
    let fallback_floor_top_mm = model
        .stories
        .iter()
        .filter_map(|s| s.sl_mm())
        .find(|sl| (*sl - bottom_z_mm).abs() <= super::DIAPHRAGM_LEVEL_TOL_MM)
        .unwrap_or(lower_top_mm)
        .max(lower_top_mm);
    let adjacent_floors = adjacent_floor_tops(model, plate, &g, bottom);
    for opening in &attr.openings {
        let [x0, z0, x1, z1] = opening.rect()?;
        let floor_top_mm = adjacent_floors
            .iter()
            .filter(|([start, end], _)| x0 < *end && x1 > *start)
            .map(|(_, top)| *top)
            .reduce(f64::max)
            .unwrap_or(fallback_floor_top_mm);
        if x0 < -tolerance_mm
            || x1 > wall_length_mm + tolerance_mm
            || z0 < -tolerance_mm
            || bottom_z_mm + z1 > wall_top_z_mm + tolerance_mm
            || (bottom_z_mm + z0 <= floor_top_mm + tolerance_mm
                && bottom_z_mm + z1 >= upper_range[0] - tolerance_mm)
        {
            return None;
        }
    }
    let dimensions = [
        opening_width_mm,
        opening_height_mm,
        wall_length_mm,
        wall_height_mm,
    ];
    dimensions
        .iter()
        .all(|v| v.is_finite() && *v > 0.0)
        .then_some(RcWallOpeningGeometry {
            opening_width_mm,
            opening_height_mm,
            wall_length_mm,
            wall_height_mm,
        })
}

fn adjacent_floor_tops(
    model: &Model,
    plate: Option<&WallPlate>,
    wall: &WallElementGeometry,
    bottom_girder: &ElementData,
) -> Vec<([f64; 2], f64)> {
    let support = SupportMemberId::Primary(bottom_girder.id);
    let Some((a, b)) = model.support_member_axis(support) else {
        return Vec::new();
    };
    let (origin, direction) = plate
        .and_then(|plate| plate.boundary_coords(model))
        .and_then(|points| {
            let origin = *points.first()?;
            points.iter().skip(1).find_map(|p| {
                let distance = dot(sub(*p, origin), wall.ex_bottom);
                (distance.abs() > 1e-6).then_some((origin, distance.signum()))
            })
        })
        .unwrap_or((model.nodes[wall.bottom[0].index()].coord, 1.0));
    let start_mm = direction * dot(sub(a, origin), wall.ex_bottom);
    let end_mm = direction * dot(sub(b, origin), wall.ex_bottom);
    let mut floors = Vec::new();
    for region in &model.floor_assignment_regions.regions {
        let Some(id) = region.assignment.plate() else {
            continue;
        };
        let edges = region
            .boundary
            .iter()
            .filter(|edge| edge.support == support);
        for edge in edges {
            if let Ok(slab) = model.resolved_slab_placement(id) {
                let [a, b] = edge.span.map(|t| start_mm + t * (end_mm - start_mm));
                floors.push(([a.min(b), a.max(b)], slab.top_z_mm));
            }
        }
    }
    floors
}

fn effective_opening(openings: &[WallOpening], mode: MultiOpeningMode) -> Option<(f64, f64)> {
    match openings {
        [one] => {
            one.validate().ok()?;
            Some((one.width, one.height))
        }
        [a, b] => {
            a.validate().ok()?;
            b.validate().ok()?;
            let ar = a.rect()?;
            let br = b.rect()?;
            let gap_mm = ar[0].max(br[0]) - ar[2].min(br[2]);
            let vertical_gap_mm = ar[1].max(br[1]) - ar[3].min(br[3]);
            if gap_mm < 0.0 && vertical_gap_mm < 0.0 {
                return None;
            }
            let envelope = a.envelope(b)?;
            let use_envelope = match mode {
                MultiOpeningMode::Equivalent => false,
                MultiOpeningMode::Envelope => true,
                MultiOpeningMode::DefaultEnvelope if gap_mm > 0.0 => true,
                MultiOpeningMode::Auto if gap_mm > 0.0 => {
                    gap_mm < 1000.0 || gap_mm < 1.5 * envelope.height
                }
                _ => return None,
            };
            if use_envelope {
                Some((envelope.width, envelope.height))
            } else {
                let width_mm = a.width + b.width;
                Some((width_mm, (a.area() + b.area()) / width_mm))
            }
        }
        _ => None,
    }
}

/// 上下辺の両節点IDに一致する水平線材があるかを返す。側柱の有無は問わない。
pub fn wall_is_framed(data: &ElementData, model: &Model) -> bool {
    let Some(g) = super::wall_element_geometry(data, model) else {
        return false;
    };
    wall_is_framed_with(&g, model)
}

fn wall_is_framed_with(g: &super::WallElementGeometry, model: &Model) -> bool {
    has_girder(model, g.bottom[0], g.bottom[1]) && has_girder(model, g.top[0], g.top[1])
}

/// 成立する壁と周辺線材の材料区分が不整合なら、是正内容を返す。
pub fn wall_frame_category_issue(data: &ElementData, model: &Model) -> Option<String> {
    if data.kind != ElementKind::Wall || !is_rc_wall(data, model) || !wall_is_seismic(data, model) {
        return None;
    }
    let g = super::wall_element_geometry(data, model)?;
    let edges = [
        (g.bottom[0], g.bottom[1]),
        (g.top[0], g.top[1]),
        (g.bottom[0], g.top[0]),
        (g.bottom[1], g.top[1]),
    ];
    for e in &model.elements {
        if !e.kind.is_primary_frame_support() || e.nodes.len() < 2 {
            continue;
        }
        let (n0, n1) = (e.nodes[0], e.nodes[1]);
        if !edges
            .iter()
            .any(|(a, b)| (*a == n0 && *b == n1) || (*a == n1 && *b == n0))
        {
            continue;
        }
        let Some(mat) = model.element_material(e) else {
            continue;
        };
        if mat.category != MaterialCategory::Concrete {
            return Some(format!(
                "耐震壁 ID {} はRC 造ですが、周辺架構の部材 ID {} の材料「{}」の区分は{}です。\
                 耐震壁と周辺架構の構造種別を揃えてください。\
                 壁エレメントは壁と周辺架構を一体の耐震要素としてモデル化するため、\
                 混合構造は扱えません。",
                data.id.0,
                e.id.0,
                mat.name,
                mat.category.label()
            ));
        }
    }
    None
}

fn has_girder(model: &Model, a: NodeId, b: NodeId) -> bool {
    model.elements.iter().any(|e| {
        if !e.kind.is_primary_frame_support() || e.nodes.len() < 2 {
            return false;
        }
        let (n0, n1) = (e.nodes[0], e.nodes[1]);
        if !((n0 == a && n1 == b) || (n0 == b && n1 == a)) {
            return false;
        }
        let (Some(p0), Some(p1)) = (model.nodes.get(n0.index()), model.nodes.get(n1.index()))
        else {
            return false;
        };
        let (dx, dy, dz) = (
            p1.coord[0] - p0.coord[0],
            p1.coord[1] - p0.coord[1],
            p1.coord[2] - p0.coord[2],
        );
        let lp = (dx * dx + dy * dy).sqrt();
        lp > 1e-9 && dz.abs() <= 0.05 * lp
    })
}

/// 壁板厚 [mm]（RcWall 形状 → Section.thickness → Section.width の順）。
pub(crate) fn wall_thickness(data: &ElementData, model: &Model) -> Option<f64> {
    let sec = data
        .section
        .and_then(|sid| model.sections.get(sid.index()))?;
    let t = match &sec.shape {
        Some(SectionShape::RcWall { thickness, .. }) => *thickness,
        _ => sec.thickness.unwrap_or(sec.width),
    };
    (t > 0.0).then_some(t)
}

#[cfg(test)]
mod opening_tests {
    use super::*;

    fn opening(width: f64, height: f64, x_mm: f64, z_mm: f64) -> WallOpening {
        WallOpening {
            width,
            height,
            offset: Some([x_mm, z_mm]),
        }
    }

    #[test]
    fn equivalent_opening_preserves_total_width_and_area() {
        let openings = [
            opening(600.0, 800.0, 700.0, 500.0),
            opening(400.0, 500.0, 2700.0, 500.0),
        ];
        assert_eq!(
            effective_opening(&openings, MultiOpeningMode::Equivalent),
            Some((1000.0, 680.0))
        );
        assert_eq!(
            effective_opening(&openings, MultiOpeningMode::default()),
            Some((2400.0, 800.0))
        );
    }

    #[test]
    fn auto_uses_horizontal_gap_with_both_thresholds_inclusive() {
        for (height_mm, threshold_mm, envelope_height_mm) in
            [(350.0, 1200.0, 800.0), (250.0, 1000.0, 600.0)]
        {
            let left = opening(300.0, height_mm, 500.0, 700.0);
            let right = |gap_mm| opening(300.0, height_mm, 800.0 + gap_mm, 800.0 + height_mm);
            assert_eq!(
                effective_opening(
                    &[right(threshold_mm - 1.0), left.clone()],
                    MultiOpeningMode::Auto
                ),
                Some((threshold_mm + 599.0, envelope_height_mm))
            );
            assert_eq!(
                effective_opening(&[left, right(threshold_mm)], MultiOpeningMode::Auto),
                Some((600.0, height_mm))
            );
        }
    }

    #[test]
    fn overlapping_horizontal_projections_require_an_explicit_mode() {
        let openings = [
            opening(600.0, 350.0, 700.0, 500.0),
            opening(400.0, 500.0, 800.0, 1500.0),
        ];
        assert_eq!(
            effective_opening(&openings, MultiOpeningMode::DefaultEnvelope),
            None
        );
        assert_eq!(effective_opening(&openings, MultiOpeningMode::Auto), None);
        assert_eq!(
            effective_opening(&openings, MultiOpeningMode::Envelope),
            Some((600.0, 1500.0))
        );
        assert_eq!(
            effective_opening(&openings, MultiOpeningMode::Equivalent),
            Some((1000.0, 410.0))
        );
    }
}
