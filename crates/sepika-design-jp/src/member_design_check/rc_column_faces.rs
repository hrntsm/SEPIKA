use std::collections::HashMap;

use sepika_core::adjacency::NodeAdjacency;
use sepika_core::dof::Dof;
use sepika_core::face_distance::{RcColumnGirderFace, RcColumnGirderFaces};
use sepika_core::geom::vec3::{cross, dot, sub, unit};
use sepika_core::ids::{ElemId, NodeId};
use sepika_core::model::{ElementData, FrameSectionUse, Model};
use sepika_element::frame::beam::MemberForces;
use sepika_solver::statics::linear::{RcColumnFaceEnds, RcColumnFaceForce, RcColumnSectionForces};

use crate::design_position::{design_positions, prepared_end_positions};
use crate::rc::ColumnSupportSpan;
use crate::{CheckOutcome, CheckResult};

pub(super) fn support_span(
    geometry: Option<&RcColumnGirderFaces>,
    model: &Model,
    adjacency: &NodeAdjacency,
    elem: &ElementData,
    length_mm: f64,
) -> ColumnSupportSpan {
    if let Some(g) = geometry {
        if !g.has_positive_span || g.ends.iter().flatten().any(Result::is_err) {
            return ColumnSupportSpan::Unknown;
        }
        if let [Some(Ok(i)), Some(Ok(j))] = &g.ends {
            return ColumnSupportSpan::Confirmed(
                g.outer_mm[1].unwrap_or(j.position_mm) - g.outer_mm[0].unwrap_or(i.position_mm),
            );
        }
    }
    let [Some(&i), Some(&j)] = [elem.nodes.first(), elem.nodes.get(1)] else {
        return ColumnSupportSpan::Unknown;
    };
    let [a, b] = match model.primary_frame_axis_ends(elem) {
        Ok(Some(ends)) => ends,
        Ok(None) => match model.node(i).zip(model.node(j)) {
            Some((a, b)) => [a.coord, b.coord],
            None => return ColumnSupportSpan::Unknown,
        },
        Err(_) => return ColumnSupportSpan::Unknown,
    };
    let axis = sub(b, a);
    let Some(direction) = unit(axis) else {
        return ColumnSupportSpan::Unknown;
    };
    let panel_offsets = [
        elem.rigid_zone.panel_offset_i,
        elem.rigid_zone.panel_offset_j,
    ];
    let positions = [0, 1].map(|side| {
        let node = [i, j][side];
        let face = geometry.and_then(|faces| faces.ends[side].as_ref());
        match face {
            Some(Ok(face))
                if face.length_mm == length_mm
                    && (0.0..=length_mm).contains(&face.position_mm)
                    && has_anchored_girders(model, adjacency, node, direction) =>
            {
                Some(face.position_mm)
            }
            _ if elem.end_offsets_mm[side] == [0.0; 3]
                && panel_offsets[side] == 0.0
                && laterally_fixed(model, node, axis) =>
            {
                Some(side as f64 * length_mm)
            }
            _ => None,
        }
    });
    match positions {
        [Some(i), Some(j)] => ColumnSupportSpan::Confirmed(j - i),
        _ => ColumnSupportSpan::Unknown,
    }
}

fn laterally_fixed(model: &Model, id: NodeId, axis: [f64; 3]) -> bool {
    model.node(id).is_some_and(|node| {
        [Dof::Ux, Dof::Uy, Dof::Uz]
            .into_iter()
            .enumerate()
            .all(|(k, dof)| {
                node.restraint.is_fixed(dof)
                    || (axis[k] != 0.0 && (0..3).filter(|&j| j != k).all(|j| axis[j] == 0.0))
            })
    })
}

fn has_anchored_girders(
    model: &Model,
    adjacency: &NodeAdjacency,
    joint: NodeId,
    column_direction: [f64; 3],
) -> bool {
    let Some(origin) = model.node(joint).map(|node| node.coord) else {
        return false;
    };
    let mut first_direction = None;
    for beam in adjacency.elements_at(model, joint).filter(|beam| {
        model
            .element_section(beam)
            .and_then(|section| section.frame_use)
            == Some(FrameSectionUse::Girder)
    }) {
        let Some((side, &end)) = beam.nodes.iter().enumerate().find(|(_, n)| **n != joint) else {
            continue;
        };
        if side >= 2 || beam.end_offsets_mm != [[0.0; 3]; 2] {
            continue;
        }
        if !laterally_fixed(model, end, column_direction) {
            continue;
        }
        let Some(direction) = model
            .node(end)
            .and_then(|node| unit(sub(node.coord, origin)))
        else {
            continue;
        };
        if let Some(first) = first_direction {
            if dot(cross(first, direction), column_direction).abs() > 1.0e-6 {
                return true;
            }
        } else {
            first_direction = Some(direction);
        }
    }
    false
}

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
    station: f64,
    provisions: crate::rc::ProvisionCheck,
) {
    let warning = provisions.warning_suffix();
    let component = provisions.provision_component();
    let rows = &mut checks[first..];
    let checked = rows
        .iter()
        .position(|(_, xi, outcome)| *xi == station && matches!(outcome, CheckOutcome::Checked(_)));
    if let Some(index) = checked {
        if let CheckOutcome::Checked(result) = &mut rows[index].2 {
            result.components.extend(component);
            result.detail.push_str(&warning);
        }
    } else if let Some(component) = component {
        checks.push((
            id,
            station,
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
