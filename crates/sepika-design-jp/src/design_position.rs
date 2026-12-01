//! 危険断面位置（断面検定を行う部材軸上の位置）。
//!
//! - [`crate::design_position::design_positions`] — 公称フェースに基づく危険断面位置（正規化座標 \[0,1\]）
//! - [`crate::design_position::is_near_design_position`] — 内力の評価位置が危険断面位置と一致するか
//!

use sepika_core::model::ElementData;

/// 公称フェースに基づく危険断面位置を正規化座標 \[0,1\] で返す。
/// 通常RC柱検定の実材端面や、RC梁QD1の専用検定位置は含まない。
///
/// 材軸長 `geom_len` は [mm]。材中央がフェース間の外なら含めず、区間が不成立なら空。返り値は昇順。
pub fn design_positions(elem: &ElementData, geom_len: f64) -> Vec<f64> {
    nominal_design_positions(elem, geom_len, false).0
}

pub(crate) fn normal_design_positions(
    elem: &ElementData,
    length_mm: f64,
    steel_girder: bool,
) -> Vec<f64> {
    if !steel_girder {
        return design_positions(elem, length_mm);
    }
    vec![0.0, 0.5, 1.0]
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

/// 準備計算の公称フェースを材軸全長比 ξ に換算して i/j 順で返す。材軸長は [mm]。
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
