use std::collections::HashMap;

use sepika_core::face_distance::{RcColumnGirderFace, RcColumnGirderFaces};
use sepika_core::ids::ElemId;
use sepika_core::model::ElementData;
use sepika_element::frame::beam::MemberForces;
use sepika_solver::statics::linear::{RcColumnFaceEnds, RcColumnFaceForce, RcColumnSectionForces};

use crate::design_position::{design_positions, prepared_end_positions};
use crate::{CheckOutcome, CheckResult};

pub(super) fn response_index(
    rows: &[(ElemId, RcColumnFaceEnds)],
) -> HashMap<ElemId, Option<&RcColumnFaceEnds>> {
    let mut index = HashMap::new();
    for (id, ends) in rows {
        index
            .entry(*id)
            .and_modify(|entry| *entry = None)
            .or_insert(Some(ends));
    }
    index
}

pub(super) fn response<'a>(
    table: &HashMap<ElemId, Option<&'a RcColumnFaceEnds>>,
    id: ElemId,
    side: usize,
    face: RcColumnGirderFace,
) -> Result<&'a RcColumnSectionForces, String> {
    face_response(table, id, side, face)?
        .forces
        .as_ref()
        .map_err(Clone::clone)
}

pub(super) fn face_response<'a>(
    table: &HashMap<ElemId, Option<&'a RcColumnFaceEnds>>,
    id: ElemId,
    side: usize,
    face: RcColumnGirderFace,
) -> Result<&'a RcColumnFaceForce, String> {
    let ends = table
        .get(&id)
        .copied()
        .ok_or("同じ解析結果に対応する実材端面の断面力がありません")?
        .ok_or("同じ柱の実材端面の断面力が重複しています")?;
    let saved = ends[side]
        .as_ref()
        .ok_or("同じ解析結果に対応する実材端面の断面力がありません")?
        .as_ref()
        .map_err(Clone::clone)?;
    if saved.face != face {
        return Err("解析結果と検定対象の実材端面位置または材軸長が一致しません".into());
    }
    Ok(saved)
}

pub(super) fn available_face_components(forces: &RcColumnSectionForces) -> [Option<f64>; 6] {
    std::array::from_fn(|i| {
        forces[i]
            .as_ref()
            .ok()
            .copied()
            .filter(|value| value.is_finite())
    })
}

pub(super) fn component_issues(forces: &RcColumnSectionForces) -> Option<String> {
    let reasons = [
        "軸力N",
        "せん断Qy",
        "せん断Qz",
        "ねじりMx",
        "曲げMy",
        "曲げMz",
    ]
    .into_iter()
    .zip(forces)
    .filter_map(|(name, value)| {
        value
            .as_ref()
            .err()
            .map(|reason| format!("{name}が未算定です（{reason}）"))
    })
    .collect::<Vec<_>>();
    (!reasons.is_empty()).then(|| reasons.join("。"))
}

pub(super) fn regular_positions(
    geometry: &RcColumnGirderFaces,
    elem: &ElementData,
    length_mm: f64,
) -> Vec<f64> {
    if !geometry.has_positive_span {
        return Vec::new();
    }
    if geometry.ends.iter().all(Option::is_none) {
        return design_positions(elem, length_mm);
    }
    let mut result = vec![0.5];
    for (side, xi) in prepared_end_positions(elem, length_mm)
        .into_iter()
        .enumerate()
    {
        if geometry.ends[side].is_none() {
            result.push(xi);
        }
    }
    result.sort_by(f64::total_cmp);
    result.dedup();
    let limits = geometry.ends.each_ref().map(|end| {
        end.as_ref()
            .and_then(|end| end.as_ref().ok())
            .map(|face| face.position_mm / face.length_mm)
    });
    result.retain(|&xi| {
        limits[0].is_none_or(|bound| xi > bound) && limits[1].is_none_or(|bound| xi < bound)
    });
    result
}

pub(super) fn long_shear_ends(
    geometry: Option<&RcColumnGirderFaces>,
    elem: &ElementData,
    length_mm: f64,
    recorded: &MemberForces,
    verified_faces: [Option<[Option<f64>; 6]>; 2],
) -> [Option<[Option<f64>; 6]>; 2] {
    if !length_mm.is_finite() || length_mm <= 0.0 {
        return [None; 2];
    }
    let faces = elem.rigid_zone.face_stations(length_mm);
    std::array::from_fn(|side| {
        if geometry.is_some_and(|geometry| geometry.ends[side].is_some()) {
            return verified_faces[side];
        }
        let (xi, _) = faces[side]?;
        let mut hits = recorded.at.iter().filter(|(pos, _)| *pos == xi);
        let (_, forces) = hits.next()?;
        hits.next()
            .is_none()
            .then(|| crate::available_components(*forces))
    })
}

pub(super) fn add_provisions(
    checks: &mut Vec<(ElemId, f64, CheckOutcome)>,
    first: usize,
    id: ElemId,
    provisions: crate::rc::ProvisionCheck,
) {
    let warning = provisions.warning_suffix();
    let component = provisions.provision_component();
    let rows = &mut checks[first..];
    let center = rows
        .iter()
        .position(|(_, xi, outcome)| *xi == 0.5 && matches!(outcome, CheckOutcome::Checked(_)));
    if let Some(index) = center {
        if let CheckOutcome::Checked(result) = &mut rows[index].2 {
            result.components.extend(component);
            result.detail.push_str(&warning);
        }
    } else if let Some(component) = component {
        checks.push((
            id,
            0.5,
            CheckOutcome::Checked(CheckResult {
                basis: "RC柱の構造規定".into(),
                detail: warning,
                components: vec![component],
            }),
        ));
    } else if !warning.is_empty() {
        if let Some(result) = rows.iter_mut().find_map(|(_, _, outcome)| match outcome {
            CheckOutcome::Checked(result) => Some(result),
            _ => None,
        }) {
            result.detail.push_str(&warning);
        } else if let Some((_, _, CheckOutcome::Skipped { reason })) = rows.first_mut() {
            reason.push_str(&warning);
        }
    }
}
