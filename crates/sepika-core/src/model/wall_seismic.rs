//! 壁エレメントの成立判定。

use super::{
    ElementData, ElementKind, FrameSectionUse, MaterialCategory, Model, MultiOpeningMode, Section,
    SupportMemberId, WallElementGeometry, WallOpening, WallPlate,
};
use crate::geom::vec3::{dot, sub};
use crate::ids::NodeId;
use crate::section_shape::SectionShape;

/// 開口周比 r0 = √(h0·l0/(h·l))。`h`・`l` が 0 以下なら 0。
pub fn wall_opening_ratio_r0(h0: f64, l0: f64, h: f64, l: f64) -> f64 {
    if h <= 0.0 || l <= 0.0 {
        return 0.0;
    }
    ((h0 * l0) / (h * l)).max(0.0).sqrt()
}

impl Model {
    /// RC壁を配置するための縦筋・横筋と材種を確認する。
    pub fn validate_wall_reinforcement(&self, section: &Section) -> Result<(), String> {
        let Some(shape @ SectionShape::RcWall { .. }) = section.shape.as_ref() else {
            return Ok(());
        };
        shape.validate_wall_bars()?;
        for (role, id) in [
            ("縦筋", section.rebar_material),
            ("横筋", section.shear_rebar_material),
        ] {
            if !id
                .and_then(|id| self.materials.get(id.index()))
                .is_some_and(|m| {
                    m.category == MaterialCategory::Rebar
                        && crate::material_grade::standard_deformed_rebar_strength(&m.name)
                            .is_some()
                })
            {
                return Err(format!("RC壁の{role}の異形鉄筋材料を指定してください"));
            }
        }
        Ok(())
    }

    /// 壁版に新たに割り当てる断面の候補。主材料が未指定の断面も含む。
    pub fn wall_section_selectable(&self, section: &Section) -> bool {
        section.frame_use == Some(FrameSectionUse::Wall)
            && section.has_positive_thickness()
            && !self.wall_section_uses_steel(section)
            && self.validate_wall_reinforcement(section).is_ok()
    }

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

/// 耐震壁の成立条件を判定する。開口のあるRC壁は、告示とRC規準の両条件を満たす必要がある。
/// 開口のない暫定壁は、断面が未設定なら厚さの判定を省略する。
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
    let thickness = wall_thickness(data, model);
    if thickness.is_some_and(|t| !t.is_finite() || t < 120.0) {
        return false;
    }
    match rc_wall_opening_assessment(data, model) {
        Ok(None) => true,
        Ok(Some(opening)) => thickness.is_some() && opening.meets_thresholds(),
        Err(_) => false,
    }
}

/// 告示の開口周比に用いる開口と周辺架構の寸法 \[mm\]。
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
        wall_opening_ratio_r0(
            self.opening_height_mm,
            self.opening_width_mm,
            self.wall_height_mm,
            self.wall_length_mm,
        )
    }

    /// せん断耐力の開口低減に渡す寸法 (l0, h0, h, l) \[mm\]。
    pub fn strength_dimensions(self) -> (f64, f64, f64, f64) {
        (
            self.opening_width_mm,
            self.opening_height_mm,
            self.wall_height_mm,
            self.wall_length_mm,
        )
    }
}

/// RC規準19条4項の開口投影長さ・投影高さ、側柱を含む全せいおよび上下階FL差 \[mm\]。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RcWallOpeningProjection {
    pub opening_width_mm: f64,
    pub opening_height_mm: f64,
    pub wall_length_mm: f64,
    pub wall_height_mm: f64,
}

impl RcWallOpeningProjection {
    /// RC規準の損傷制御で用いる開口幅と見付面積の低減率 (r1, r2)。壁長と階高は正とする。
    pub fn reduction_factors(self) -> (f64, f64) {
        let width_ratio = self.opening_width_mm / self.wall_length_mm;
        let area_ratio = width_ratio * (self.opening_height_mm / self.wall_height_mm);
        (1.0 - 1.1 * width_ratio, 1.0 - 1.1 * area_ratio.sqrt())
    }
}

/// 開口付きRC壁の成立判定に用いる、告示とRC規準それぞれの幾何 \[mm\]。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RcWallOpeningAssessment {
    pub notification: RcWallOpeningGeometry,
    pub standard: RcWallOpeningProjection,
}

impl RcWallOpeningAssessment {
    /// 告示の開口周比。
    pub fn r0(self) -> f64 {
        self.notification.r0()
    }

    /// RC規準19条の損傷制御で用いる見付面積の低減率。
    pub fn r2(self) -> f64 {
        self.standard.reduction_factors().1
    }

    /// 告示とRC規準の両方の開口制限を満たすか。
    pub fn meets_thresholds(self) -> bool {
        self.r0() <= 0.4 && self.r2() >= 0.6
    }

    /// 各規定に用いた開口寸法・壁寸法 \[mm\] と判定値を表示する。
    pub fn description(self) -> String {
        let law = self.notification;
        let rc = self.standard;
        format!(
            "告示 r0={:.8}（開口幅・高さ {:.3}×{:.3} mm、柱心間・梁基準高さ {:.3}×{:.3} mm）、\
             RC規準 r2={:.8}（水平・鉛直投影 {:.3}×{:.3} mm、全せい・上下階FL差 {:.3}×{:.3} mm）",
            self.r0(),
            law.opening_width_mm,
            law.opening_height_mm,
            law.wall_length_mm,
            law.wall_height_mm,
            self.r2(),
            rc.opening_width_mm,
            rc.opening_height_mm,
            rc.wall_length_mm,
            rc.wall_height_mm,
        )
    }

    /// 告示とRC規準の閾値で耐震壁の成立条件を外れる理由を表示する。
    pub fn exclusion_reason(self) -> Option<String> {
        (!self.meets_thresholds()).then(|| {
            format!(
                "開口付き耐震壁の成立条件（告示 r0≤0.4 かつ RC規準 r2≥0.6）を満たしません。{}",
                self.description()
            )
        })
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum RcWallOpeningIssue {
    /// 既知の入力で、開口付き耐震壁のモデル化の範囲を外れる。
    Outside(String),
    /// 成立の判断に必要な入力・配置を確認できない。
    Unresolved(String),
}

impl std::fmt::Display for RcWallOpeningIssue {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Outside(reason) | Self::Unresolved(reason) => formatter.write_str(reason),
        }
    }
}

/// 開口付きRC壁の二つの成立判定値を返す。無開口は None、確認できない幾何は理由付きで返す。
/// 閾値を外れる場合も、算定できた判定値は保持する。
pub fn rc_wall_opening_assessment(
    data: &ElementData,
    model: &Model,
) -> Result<Option<RcWallOpeningAssessment>, RcWallOpeningIssue> {
    let Some(attr) = model.wall_attrs.iter().find(|a| a.elem == data.id) else {
        return Ok(None);
    };
    if attr.openings.is_empty() && attr.opening_area == 0.0 {
        return Ok(None);
    }
    let geometry = resolve_rc_wall_opening_geometry(data, model, &attr.openings)?;
    let notification = geometry.notification;
    let standard = rc_wall_opening_projection(model, &geometry).map_err(|reason| {
        if notification.r0() > 0.4 {
            RcWallOpeningIssue::Outside(format!(
                "告示の開口周比 r0={:.8} が上限0.4を超えます（開口幅・高さ {:.3}×{:.3} mm、\
                     柱心間・梁基準高さ {:.3}×{:.3} mm）。RC規準 r2 は未算定です。{reason}",
                notification.r0(),
                notification.opening_width_mm,
                notification.opening_height_mm,
                notification.wall_length_mm,
                notification.wall_height_mm,
            ))
        } else {
            RcWallOpeningIssue::Unresolved(format!(
                "告示の開口周比 r0={:.8}。RC規準 r2 は未算定です。{reason}",
                notification.r0(),
            ))
        }
    })?;
    Ok(Some(RcWallOpeningAssessment {
        notification,
        standard,
    }))
}

/// 開口条件が未確認のため解析できないRC壁の理由を返す。
pub fn rc_wall_opening_unresolved_reason(data: &ElementData, model: &Model) -> Option<String> {
    if data.kind != ElementKind::Wall
        || !is_rc_wall(data, model)
        || wall_uses_steel(data, model)
        || wall_thickness(data, model).is_some_and(|t| t.is_finite() && t < 120.0)
        || model
            .wall_attrs
            .iter()
            .any(|attr| attr.elem == data.id && attr.slit.any())
    {
        return None;
    }
    match rc_wall_opening_assessment(data, model) {
        Err(RcWallOpeningIssue::Unresolved(reason)) => Some(reason),
        Ok(Some(opening))
            if opening.meets_thresholds()
                && !wall_thickness(data, model).is_some_and(f64::is_finite) =>
        {
            Some(format!("壁厚を確定できません。{}", opening.description()))
        }
        _ => None,
    }
    .map(|reason| format!("壁 ID {} の耐震壁成立判定: {reason}", data.id.0))
}

/// 告示の開口周比とせん断剛性の開口低減に用いる幾何 \[mm\]。
/// 無開口または周辺架構・開口配置が告示の計算に適さないときは None。
pub fn rc_wall_opening_geometry(
    data: &ElementData,
    model: &Model,
) -> Option<RcWallOpeningGeometry> {
    let attr = model.wall_attrs.iter().find(|a| a.elem == data.id)?;
    resolve_rc_wall_opening_geometry(data, model, &attr.openings)
        .ok()
        .map(|geometry| geometry.notification)
}

struct ResolvedRcWallOpenings<'a> {
    notification: RcWallOpeningGeometry,
    wall: WallElementGeometry,
    columns: [&'a ElementData; 2],
    rectangles: Vec<[f64; 4]>,
}

fn resolve_rc_wall_opening_geometry<'a>(
    data: &ElementData,
    model: &'a Model,
    openings: &[WallOpening],
) -> Result<ResolvedRcWallOpenings<'a>, RcWallOpeningIssue> {
    use RcWallOpeningIssue::{Outside, Unresolved};
    if openings.is_empty() {
        return Err(Unresolved("位置・寸法を持つ開口がありません。".into()));
    }
    if openings.len() > 2 {
        return Err(Outside(
            "一枚の耐震壁で取り扱う開口数は2個までです。".into(),
        ));
    }
    let opening_rectangles: Vec<_> = openings
        .iter()
        .map(|opening| {
            opening
                .validate()
                .map_err(|reason| Unresolved(format!("{reason}。")))?;
            opening
                .rect()
                .ok_or_else(|| Unresolved("開口の位置または寸法が不明です。".into()))
        })
        .collect::<Result<_, _>>()?;
    let g = super::wall_element_geometry(data, model)
        .ok_or_else(|| Unresolved("壁の四隅を確定できません。".into()))?;
    if data.nodes.len() != 4 {
        return Err(Outside("開口付き耐震壁は四節点の壁が対象です。".into()));
    }
    let (opening_width_mm, opening_height_mm) =
        effective_opening(openings, model.multi_opening_mode).ok_or_else(|| {
            Outside(
                "開口が重なるか、水平投影が重なる・接する開口に明示的な取扱いがありません。".into(),
            )
        })?;
    let plate = model
        .generated_wall_origins
        .get(&data.id)
        .and_then(|&id| model.wall_plate(id));
    let axis = |edge: [NodeId; 2], usage, label| {
        let edge_members = || {
            model.elements.iter().filter(|e| {
                e.kind.is_primary_frame_support()
                    && (e.nodes.as_slice() == edge || e.nodes.as_slice() == [edge[1], edge[0]])
            })
        };
        let member_use = |member| model.element_section(member).and_then(|s| s.frame_use);
        if edge_members().any(|member| member_use(member).is_none()) {
            return Err(Unresolved(format!("{label}の断面または用途が不明です。")));
        }
        let mut candidates = edge_members().filter(|member| member_use(member) == Some(usage));
        let member = candidates
            .next()
            .ok_or_else(|| Outside(format!("{label}がありません。")))?;
        if candidates.next().is_some() {
            return Err(Unresolved(format!("{label}の候補が重複しています。")));
        }
        Ok(member)
    };
    let bottom = axis(g.bottom, FrameSectionUse::Girder, "下側の大梁")?;
    let top = axis(g.top, FrameSectionUse::Girder, "上側の大梁")?;
    let columns = [
        axis(
            [g.bottom[0], g.top[0]],
            FrameSectionUse::Column,
            "一方の側柱",
        )?,
        axis(
            [g.bottom[1], g.top[1]],
            FrameSectionUse::Column,
            "反対側の側柱",
        )?,
    ];
    let mut column_points = [[0.0; 3]; 2];
    let tolerance_mm = 1e-6;
    for (member, point) in columns.iter().zip(&mut column_points) {
        let node = |id| {
            model
                .node(id)
                .map(|node| node.coord)
                .ok_or_else(|| Unresolved(format!("側柱 ID {} の節点がありません。", member.id.0)))
        };
        let a = node(member.nodes[0])?;
        let b = node(member.nodes[1])?;
        if member.end_offsets_mm != [[0.0; 3]; 2] || (b[0] - a[0]).hypot(b[1] - a[1]) > tolerance_mm
        {
            return Err(Outside(format!(
                "側柱 ID {} に偏心または傾斜があります。",
                member.id.0
            )));
        }
        *point = a;
    }
    let wall_length_mm = (column_points[1][0] - column_points[0][0])
        .hypot(column_points[1][1] - column_points[0][1]);
    let lower = model
        .calculation_beam_placement(SupportMemberId::Primary(bottom.id))
        .map_err(Unresolved)?;
    let upper = model
        .calculation_beam_placement(SupportMemberId::Primary(top.id))
        .map_err(Unresolved)?;
    for beam in [&lower, &upper] {
        if (beam.actual_ends[0][2] - beam.actual_ends[1][2]).abs() > tolerance_mm {
            return Err(Outside("上下の大梁は水平な部材が対象です。".into()));
        }
    }
    let mid_xy = [g.bottom_center[0], g.bottom_center[1]];
    let range = |beam: &super::BeamPlacement| {
        beam.vertical_range(mid_xy)
            .map_err(Unresolved)?
            .ok_or_else(|| {
                Unresolved("大梁の実断面と壁の位置から梁上下面を確定できません。".into())
            })
    };
    let lower_top_mm = range(&lower)?[1];
    let upper_range = range(&upper)?;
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
    for &[x0, z0, x1, z1] in &opening_rectangles {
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
        {
            return Err(Unresolved("開口の範囲が壁面内に収まりません。".into()));
        }
        if bottom_z_mm + z0 <= floor_top_mm + tolerance_mm
            && bottom_z_mm + z1 >= upper_range[0] - tolerance_mm
        {
            return Err(Outside(
                "開口が下側の床と上側の大梁の両方に達します。".into(),
            ));
        }
    }
    let dimensions = [
        opening_width_mm,
        opening_height_mm,
        wall_length_mm,
        wall_height_mm,
    ];
    if !dimensions.iter().all(|v| v.is_finite() && *v > 0.0) {
        return Err(Unresolved(
            "開口または周辺架構の有限な正の寸法を得られません。".into(),
        ));
    }
    Ok(ResolvedRcWallOpenings {
        notification: RcWallOpeningGeometry {
            opening_width_mm,
            opening_height_mm,
            wall_length_mm,
            wall_height_mm,
        },
        wall: g,
        columns,
        rectangles: opening_rectangles,
    })
}

fn rc_wall_opening_projection(
    model: &Model,
    openings: &ResolvedRcWallOpenings<'_>,
) -> Result<RcWallOpeningProjection, String> {
    let wall = &openings.wall;
    let edge_limits = |column: &ElementData| {
        let placement = model.calculation_beam_placement(SupportMemberId::Primary(column.id))?;
        placement.section_projection_range_mm(wall.ex_bottom)
    };
    let left = edge_limits(openings.columns[0])?;
    let right = edge_limits(openings.columns[1])?;
    let wall_length_mm = wall.lw_bottom + right[1] - left[0];
    let edge_matches_story = |edge: [NodeId; 2], story: &super::Story| {
        story.sl_mm().is_some_and(|sl| {
            edge.into_iter().all(|id| {
                model.node(id).is_some_and(|node| {
                    (node.coord[2] - sl).abs() <= super::DIAPHRAGM_LEVEL_TOL_MM
                        && model
                            .explicit_story_of_node(id)
                            .is_none_or(|assigned| assigned == story.id)
                })
            })
        })
    };
    let mut matching_heights = model.stories.windows(2).filter_map(|stories| {
        let [bottom, top] = stories else { return None };
        if !edge_matches_story(wall.bottom, bottom) || !edge_matches_story(wall.top, top) {
            return None;
        }
        Some(top.fl_mm()? - bottom.fl_mm()?)
    });
    let wall_height_mm = matching_heights
        .next()
        .filter(|height| height.is_finite() && *height > 0.0)
        .filter(|_| matching_heights.next().is_none())
        .ok_or(
            "壁の上下辺に対応する隣接階のSLと上下階のFL差を確定できません。壁隅節点の明示所属と標高を確認してください。",
        )?;
    if !wall_length_mm.is_finite() || wall_length_mm <= 0.0 {
        return Err("側柱を含む有限な正の全せいを確定できません。".into());
    }
    let opening_width_mm = combined_opening_projection_mm(&openings.rectangles, 0);
    let opening_height_mm = combined_opening_projection_mm(&openings.rectangles, 1);
    if ![opening_width_mm, opening_height_mm]
        .into_iter()
        .all(|length| length.is_finite() && length > 0.0)
    {
        return Err("開口の有限な正の投影長さを得られません。".into());
    }
    Ok(RcWallOpeningProjection {
        opening_width_mm,
        opening_height_mm,
        wall_length_mm,
        wall_height_mm,
    })
}

/// 個別開口 [左, 下, 右, 上] の水平方向（0）または鉛直方向（1）の投影の和集合長 \[mm\]。
pub fn combined_opening_projection_mm(rectangles: &[[f64; 4]], direction: usize) -> f64 {
    opening_intervals_mm(rectangles, direction)
        .iter()
        .map(|(a, b)| b - a)
        .sum()
}

/// 開口の水平投影の間で上下に連続する区間 \[mm\]。両外側の袖壁を除く。
pub fn opening_pier_ranges_mm(rectangles: &[[f64; 4]]) -> Vec<[f64; 2]> {
    opening_intervals_mm(rectangles, 0)
        .windows(2)
        .map(|pair| [pair[0].1, pair[1].0])
        .collect()
}

fn opening_intervals_mm(rectangles: &[[f64; 4]], direction: usize) -> Vec<(f64, f64)> {
    let mut ranges: Vec<_> = rectangles
        .iter()
        .map(|r| (r[direction], r[direction + 2]))
        .collect();
    ranges.sort_by(|a, b| a.0.total_cmp(&b.0));
    ranges.dedup_by(|next, prev| {
        if next.0 > prev.1 {
            return false;
        }
        prev.1 = prev.1.max(next.1);
        true
    });
    ranges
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
        crate::geom::is_horizontal_member([p0.coord, p1.coord])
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

    #[test]
    fn opening_width_and_area_reductions_use_their_respective_projections() {
        let projection = RcWallOpeningProjection {
            opening_width_mm: 1000.0,
            opening_height_mm: 187.5,
            wall_length_mm: 4000.0,
            wall_height_mm: 3000.0,
        };
        let (r1, r2) = projection.reduction_factors();
        assert!((r1 - 0.725).abs() < 1e-12);
        assert!((r2 - 0.8625).abs() < 1e-12);
    }

    #[test]
    fn combined_projection_counts_overlap_once_and_omits_gaps() {
        let rectangles = [
            [500.0, 200.0, 1100.0, 500.0],
            [800.0, 600.0, 1400.0, 1000.0],
        ];
        assert_eq!(combined_opening_projection_mm(&rectangles, 0), 900.0);
        assert_eq!(combined_opening_projection_mm(&rectangles, 1), 700.0);
    }

    #[test]
    fn 方立て壁は重なりと接触をまとめた水平投影の隙間だけを拾う() {
        let rects = [
            [900., 0., 1100., 200.],
            [100., 200., 300., 500.],
            [500., 0., 650., 100.],
            [600., 400., 700., 500.],
            [200., 0., 250., 100.],
            [700., 200., 750., 300.],
        ];
        assert_eq!(opening_pier_ranges_mm(&rects), [[300., 500.], [750., 900.]]);
        assert_eq!(combined_opening_projection_mm(&rects, 0), 650.);
        assert!(opening_pier_ranges_mm(&rects[2..4]).is_empty());
        assert!(opening_pier_ranges_mm(&rects[..1]).is_empty());
    }

    fn opening(width: f64, height: f64, x_mm: f64, z_mm: f64) -> WallOpening {
        WallOpening {
            reinforcement: None,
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
