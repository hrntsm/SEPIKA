//! 危険断面位置（断面検定を行う部材軸上の位置）。
//!
//! - [`crate::design_position::design_positions`] — 公称フェースに基づく危険断面位置（正規化座標 \[0,1\]）
//! - [`crate::design_position::is_near_design_position`] — 内力の評価位置が危険断面位置と一致するか
//!

use crate::MemberKind;
use sepika_core::adjacency::NodeAdjacency;
use sepika_core::face_distance::{rc_girder_faces_mm, rc_girder_position, rc_girder_positions};
use sepika_core::ids::ElemId;
use sepika_core::model::{ElementData, MemberPosition, Model, Section};
use sepika_core::section_shape::SectionShape;
use sepika_core::structure_kind::{member_structure_kind, StructureKind};
use std::cell::OnceCell;

/// 検定位置の区分。端部の座標は部材種別とフェース条件に従う。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CheckPosition {
    IEnd,
    Center,
    JEnd,
}

impl From<CheckPosition> for MemberPosition {
    fn from(position: CheckPosition) -> Self {
        match position {
            CheckPosition::IEnd => Self::I,
            CheckPosition::Center => Self::Center,
            CheckPosition::JEnd => Self::J,
        }
    }
}

/// 同じモデルの検定位置を繰り返し照合するための参照。
pub struct CheckPositions<'a> {
    model: &'a Model,
    adjacency: OnceCell<NodeAdjacency>,
}

impl<'a> CheckPositions<'a> {
    pub fn new(model: &'a Model) -> Self {
        Self {
            model,
            adjacency: OnceCell::new(),
        }
    }

    fn adjacency(&self) -> &NodeAdjacency {
        self.adjacency
            .get_or_init(|| NodeAdjacency::primary_frame(self.model))
    }

    pub(crate) fn rc_stations(&self, elem: &ElementData) -> Option<[f64; 3]> {
        if !self.model.has_member_end_sections(elem) || !self.model.is_general_rc_girder(elem) {
            return None;
        }
        let ends_mm = rc_girder_faces_mm(self.model, elem, self.adjacency())?;
        Some(rc_girder_positions(ends_mm, self.model.member_length(elem)))
    }

    /// 検定位置 ξ に有効な断面。一般RC大梁の中間点は内法の四分点で区分し、他の中間点は中央断面とする。
    pub fn section_at(&self, id: ElemId, xi: f64) -> Option<&'a Section> {
        let elem = self.model.element(id)?;
        if let Some(checks) = self.model.girder_run_checks.get(&id) {
            let (_, section) = checks.iter().find(|(x, _)| *x == xi)?;
            return self.model.section(*section);
        }
        if !self.model.has_member_end_sections(elem) {
            return self.model.element_section(elem);
        }
        let position = if self.model.is_general_rc_girder(elem) {
            let ends_mm = rc_girder_faces_mm(self.model, elem, self.adjacency())?;
            rc_girder_position(ends_mm, xi * self.model.member_length(elem))
        } else {
            self.classify(id, xi)
                .map_or(MemberPosition::Center, MemberPosition::from)
        };
        self.model.member_section_at(elem, position)
    }

    /// 中央と材端が一致する場合は有効な材端を優先する。ξ は材軸全長比。
    pub fn classify(&self, id: ElemId, xi: f64) -> Option<CheckPosition> {
        let elem = self.model.element(id)?;
        let kind = MemberKind::try_of_element(elem, self.model).ok()?;
        if !matches!(kind, MemberKind::Column | MemberKind::Girder) {
            return None;
        }
        let length_mm = self.model.member_length(elem);
        let nominal = prepared_end_positions(elem, length_mm);
        let structure = member_structure_kind(self.model, elem);
        let shape = self.model.element_section(elem)?.shape.as_ref();
        let at_end = |ends: [f64; 2]| {
            ends.into_iter()
                .zip([CheckPosition::IEnd, CheckPosition::JEnd])
                .find_map(|(end, label)| {
                    let matches = if xi == 0.5 || end == 0.5 {
                        xi == end
                    } else {
                        same_qd1_station(end, xi)
                    };
                    matches.then_some(label)
                })
        };
        if let Some([i, center, j]) = self.rc_stations(elem) {
            return at_end([i, j])
                .or_else(|| same_qd1_station(center, xi).then_some(CheckPosition::Center));
        }
        let ends = match (kind, structure, shape) {
            (MemberKind::Girder, StructureKind::S, _) => [0.0, 1.0],
            (
                MemberKind::Column,
                StructureKind::Rc,
                Some(SectionShape::RcColumnRect { .. } | SectionShape::RcColumnCircle { .. }),
            ) => {
                let geometry = sepika_core::face_distance::rc_column_check_faces(
                    self.model,
                    elem,
                    self.adjacency(),
                );
                if let Some(g) = &geometry {
                    for (x, end) in g
                        .outer_mm
                        .iter()
                        .zip([CheckPosition::IEnd, CheckPosition::JEnd])
                    {
                        if x.is_some_and(|mm| xi == mm / length_mm) {
                            return Some(end);
                        }
                    }
                }
                geometry.map_or(nominal, |geometry| {
                    std::array::from_fn(|side| {
                        geometry.ends[side]
                            .as_ref()
                            .and_then(|end| end.as_ref().ok())
                            .map_or(nominal[side], |face| face.position_mm / face.length_mm)
                    })
                })
            }
            _ => nominal,
        };
        if let Some(name) = at_end(ends).filter(|_| ends[0] < ends[1] || xi != 0.5) {
            return Some(name);
        }
        if xi == 0.5 {
            return Some(CheckPosition::Center);
        }
        if kind == MemberKind::Girder && matches!(shape, Some(SectionShape::RcBeamRect { .. })) {
            let geometry = crate::rc::beam_qd1_geometry(self.model, self.adjacency(), elem).ok()?;
            if !geometry.uses_material_end.into_iter().any(|v| v) {
                return None;
            }
            return at_end(geometry.end_positions);
        }
        None
    }
}

/// 柱・大梁・ブレースの内部接続点と、小梁の横補剛採否によらない取付断面。元材の i 端からの全長比。
pub fn girder_attachments(
    model: &Model,
) -> Result<std::collections::HashMap<ElemId, Vec<f64>>, String> {
    use sepika_core::model::{SecondaryMemberKind, SupportMemberId};
    let mut by_id = std::collections::HashMap::<_, Vec<f64>>::new();
    for (id, parts) in model.linear_frame_topology()?.segments {
        if parts.len() <= 1 {
            continue;
        }
        let elem = model.element(id).ok_or("分割元の部材がありません")?;
        MemberKind::try_of_element(elem, model)?;
        let length_mm = model.member_length(elem);
        by_id
            .entry(id)
            .or_default()
            .extend(parts.iter().skip(1).map(|p| p.range_mm[0] / length_mm));
    }
    for beam in model
        .beams()
        .filter(|b| b.kind == SecondaryMemberKind::Beam)
    {
        for anchor in beam.ends.anchors() {
            if let SupportMemberId::Primary(id) = anchor.support {
                let elem = model.element(id).ok_or("小梁の支持部材がありません")?;
                if MemberKind::try_of_element(elem, model)? == MemberKind::Girder
                    && anchor.position > 0.
                    && anchor.position < 1.
                {
                    by_id.entry(id).or_default().push(anchor.position);
                }
            }
        }
    }
    for points in by_id.values_mut() {
        points.sort_by(f64::total_cmp);
        points.dedup();
    }
    Ok(by_id)
}

/// 公称フェースに基づく危険断面位置を正規化座標 \[0,1\] で返す。
/// 通常RC柱検定の実材端面や、RC梁QD1の専用検定位置は含まない。
///
/// 材軸長 `geom_len` は \[mm\]。材中央がフェース間の外なら含めず、区間が不成立なら空。返り値は昇順。
pub fn design_positions(elem: &ElementData, geom_len: f64) -> Vec<f64> {
    nominal_design_positions(elem, geom_len, false).0
}

/// 一本材でも各分割材で保持する大梁の基本照査位置 ξ。
pub const GIRDER_STATIONS: [f64; 3] = [0., 0.5, 1.];

pub(crate) fn normal_design_positions(
    model: &Model,
    elem: &ElementData,
    length_mm: f64,
    steel_girder: bool,
) -> Vec<f64> {
    if let Some(stations) = CheckPositions::new(model).rc_stations(elem) {
        return stations.to_vec();
    }
    if !steel_girder {
        return design_positions(elem, length_mm);
    }
    GIRDER_STATIONS.to_vec()
}

pub(crate) fn nominal_design_positions(
    elem: &ElementData,
    length_mm: f64,
    require_prepared: bool,
) -> (Vec<f64>, Option<&'static str>) {
    let zone = &elem.rigid_zone;
    let faces = zone.face_stations(length_mm);
    let distances = [zone.face_i, zone.face_j];
    if distances
        .into_iter()
        .flatten()
        .any(|d| d.is_finite() && d > length_mm)
    {
        return (vec![], Some("材軸上の材端フェース位置を確認できません"));
    }
    if let [Some((i, x_i_mm)), Some((j, x_j_mm))] = faces {
        if x_i_mm >= x_j_mm {
            return (vec![], Some("両材端フェース間に正の長さがありません"));
        }
        if i >= j {
            return (vec![], Some("両材端フェース位置を全長比で区別できません"));
        }
    }
    let [i, j] = faces.map(|face| face.map(|(xi, _)| xi));
    let center_outside = i.is_some_and(|xi| xi > 0.5) || j.is_some_and(|xi| xi < 0.5);
    let mut positions = Vec::with_capacity(3);
    for (side, xi) in [i, j].into_iter().enumerate() {
        positions.extend(
            xi.or_else(|| (!require_prepared && distances[side].is_none()).then_some(side as f64)),
        );
    }
    if !center_outside {
        positions.push(0.5);
    }
    positions.sort_by(f64::total_cmp);
    positions.dedup();
    (
        positions,
        center_outside.then_some("材中央が両材端フェース間の外にあるため未算定です"),
    )
}

/// 準備計算の公称フェースを材軸全長比 ξ に換算して i/j 順で返す。材軸長は \[mm\]。
/// 位置を確認できない端は実材端の座標で表示する。
pub fn prepared_end_positions(elem: &ElementData, geom_len: f64) -> [f64; 2] {
    let faces = elem.rigid_zone.face_stations(geom_len);
    std::array::from_fn(|side| faces[side].map_or(side as f64, |(xi, _)| xi))
}

/// 実材端を使用するRC梁QD1の検定位置。断面選択には `same_qd1_station` を使う。
pub fn rc_beam_qd1_positions(geometry: crate::rc::BeamQd1Geometry) -> Option<Vec<f64>> {
    if !geometry
        .uses_material_end
        .into_iter()
        .any(|uses_end| uses_end)
    {
        return None;
    }
    let [i, j] = geometry.end_positions;
    let mut positions = vec![i, 0.5, j];
    positions.sort_by(f64::total_cmp);
    positions.dedup();
    Some(positions)
}

/// 実材端は厳密に一致させ、内部断面だけ正規化座標の丸め差を許す。
pub fn same_qd1_station(expected: f64, actual: f64) -> bool {
    if matches!(expected, 0.0 | 1.0) || matches!(actual, 0.0 | 1.0) {
        expected == actual
    } else {
        (expected - actual).abs() <= 32.0 * f64::EPSILON
    }
}

/// 指定の検定位置の一意かつ有限な保存断面力を選ぶ際の診断。
pub fn qd1_saved_station_issue(position: f64, forces: &[(f64, [f64; 6])]) -> Option<&'static str> {
    let mut rows = forces
        .iter()
        .filter(|(pos, _)| same_qd1_station(position, *pos));
    match (rows.next(), rows.next()) {
        (Some((_, force)), None) if force.iter().all(|v| v.is_finite()) => None,
        (None, _) => Some("RC梁の実材端または実柱面に対応する保存解析断面力がありません"),
        _ => Some("RC梁の実材端または実柱面の保存解析断面力が非有限、または重複しています"),
    }
}

/// 内力の評価位置 `pos` が危険断面位置 `positions` のいずれかと一致するか
/// （実材端は厳密一致、内部は 1e-6 未満）。要素が返す評価断面には解析部材の両端も含まれるため、検定側は
/// これで危険断面位置の行だけを拾う。
pub fn is_near_design_position(pos: f64, positions: &[f64]) -> bool {
    positions.iter().any(|p| {
        if matches!(pos, 0.0 | 1.0) || matches!(*p, 0.0 | 1.0) {
            pos == *p
        } else {
            (p - pos).abs() < 1e-6
        }
    })
}
