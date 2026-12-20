use std::collections::HashMap;

use sepika_core::face_distance::{RcColumnGirderFace, RcColumnGirderFaces};
use sepika_core::ids::{ElemId, WallPlateId};
use sepika_core::model::{ElementData, MemberLoadKind, Model, SupportMemberId};
use sepika_element::frame::beam::MemberForces;
use sepika_solver::statics::linear::RcColumnFaceEnds;

use super::{combine_incomplete_reasons, rc_column_faces};

type FaceResponses<'a> = HashMap<ElemId, Option<&'a RcColumnFaceEnds>>;

pub(super) enum Input {
    Ready {
        height_mm: f64,
        end_axials: [[f64; 2]; 2],
    },
    Held {
        reason: String,
        may_use_qd2: bool,
    },
}

impl Input {
    pub(super) fn hold(&self) -> Option<&str> {
        match self {
            Self::Ready { .. } => None,
            Self::Held { reason, .. } => Some(reason),
        }
    }

    pub(super) fn qd2_reason(&self) -> Option<&str> {
        match self {
            Self::Held {
                reason,
                may_use_qd2: true,
            } => Some(reason),
            _ => None,
        }
    }
}

pub(super) fn wall_holds(model: &Model) -> HashMap<ElemId, WallPlateId> {
    let mut holds = HashMap::new();
    for region in &model.wall_assignment_regions.regions {
        let Some(plate) = region
            .assignment
            .plate()
            .and_then(|id| model.wall_plate(id))
        else {
            continue;
        };
        let Some(section) = model.wall_plate_section(plate) else {
            continue;
        };
        if model.wall_section_uses_steel(section) || plate.slit.both_beam_faces() {
            continue;
        }
        let slit_locations = plate
            .slit
            .column_face
            .contains(&true)
            .then(|| {
                model
                    .wall_assignment_region_nodes(region.id)
                    .zip(plate.column_face_nodes(model))
            })
            .flatten();
        for (i, edge) in region.boundary.iter().enumerate() {
            let SupportMemberId::Primary(id) = edge.support else {
                continue;
            };
            let disconnected = slit_locations.as_ref().is_some_and(|(nodes, sides)| {
                let Some((&ni, &nj)) = nodes.get(i).zip(nodes.get((i + 1) % region.boundary.len()))
                else {
                    return false;
                };
                let edge_nodes = [ni, nj];
                ni != nj
                    && sides.iter().enumerate().any(|(side, node)| {
                        plate.slit.column_face[side]
                            && edge_nodes.contains(node)
                            && !edge_nodes.contains(&sides[1 - side])
                    })
            });
            if !disconnected
                && !model.element(id).is_some_and(|elem| {
                    model.element_section(elem).is_some_and(|sec| {
                        let section = crate::rc::AttachedSection::resolve(model, elem, sec);
                        section.has_opening(plate.id)
                    })
                })
            {
                holds.entry(id).or_insert(plate.id);
            }
        }
    }
    holds
}

fn recorded_end_axial(forces: Option<&MemberForces>, pos: f64) -> Option<f64> {
    let mut hits = forces?.at.iter().filter(|(xi, _)| *xi == pos);
    let (_, values) = hits.next()?;
    (hits.next().is_none() && values[0].is_finite()).then_some(values[0])
}

fn i_end_axial_cut_is_unambiguous(model: &Model, elem: &ElementData) -> bool {
    let axis_may_have_component = |k: usize| {
        let (Some(i), Some(j)) = (
            elem.nodes.first().and_then(|node| model.node(*node)),
            elem.nodes.get(1).and_then(|node| model.node(*node)),
        ) else {
            return true;
        };
        i.coord[k] != j.coord[k] || elem.end_offsets_mm[0][k] != elem.end_offsets_mm[1][k]
    };
    // 汎用測点は集中荷重の左側。i端荷重をまたぐと柱区間側の軸力とは限らない。
    !model
        .load_cases
        .iter()
        .flat_map(|case| &case.member)
        .any(|load| {
            load.elem == elem.id
                && matches!(load.kind, MemberLoadKind::Point { a: 0.0, p } if p != 0.0)
                && load
                    .dir
                    .into_iter()
                    .enumerate()
                    .any(|(k, c)| c != 0.0 && axis_may_have_component(k))
        })
}

#[allow(clippy::too_many_arguments)]
pub(super) fn input(
    model: &Model,
    elem: &ElementData,
    length_mm: f64,
    geometry: Option<&RcColumnGirderFaces>,
    connected_wall: Option<WallPlateId>,
    ordinary_response: Option<&MemberForces>,
    ordinary_gravity: Option<&MemberForces>,
    face_response: &FaceResponses<'_>,
    face_gravity: &FaceResponses<'_>,
) -> Input {
    let held = |reason: String, may_use_qd2| Input::Held {
        reason: format!("RC柱のQD1は未算定です（{reason}）"),
        may_use_qd2,
    };
    if !length_mm.is_finite()
        || length_mm <= 0.0
        || geometry.is_some_and(|geometry| !geometry.has_positive_span)
    {
        return held("有限で正の内法高さを持つ柱区間が成立しません".into(), false);
    }
    let distances = [elem.rigid_zone.face_i, elem.rigid_zone.face_j];
    if let Some(wall) = connected_wall {
        return held(
            format!(
                "柱に接続する壁版 ID {} の付け根位置を確認できないため、内法高さを確認できません",
                wall.0
            ),
            true,
        );
    }
    let ends = [0, 1].map(|side| {
        if let Some(face) = geometry.and_then(|geometry| geometry.ends[side].as_ref()) {
            face.as_ref().map_err(Clone::clone).and_then(|face| {
                (face.length_mm == length_mm
                    && face.position_mm.is_finite()
                    && (0.0..=length_mm).contains(&face.position_mm))
                .then_some(Some(*face))
                .ok_or_else(|| "実材端面が柱の解析材軸と一致しません".into())
            })
        } else if distances[side] == Some(0.0) {
            Ok(None)
        } else {
            Err("実材端面の位置を確認できません".into())
        }
    });
    let mut end_axials = [[0.0; 2]; 2];
    let mut height_issue = None;
    let mut axial_issue = None;
    for (side, end) in ends.iter().enumerate() {
        let name = ["i端", "j端"][side];
        let face = match end {
            Ok(face) => *face,
            Err(reason) => {
                height_issue =
                    combine_incomplete_reasons(height_issue, Some(&format!("{name}: {reason}")));
                continue;
            }
        };
        if side == 0 && face.is_none() && !i_end_axial_cut_is_unambiguous(model, elem) {
            axial_issue = combine_incomplete_reasons(
                axial_issue,
                Some("i端集中荷重の柱区間側の軸力を確認できません"),
            );
            continue;
        }
        let axial = |table: &FaceResponses<'_>, ordinary| match face {
            Some(face) => rc_column_faces::response(table, elem.id, side, face)
                .ok()
                .and_then(|forces| forces[0].as_ref().ok().copied())
                .filter(|n| n.is_finite()),
            None => recorded_end_axial(ordinary, side as f64),
        };
        let long = axial(face_gravity, ordinary_gravity);
        let response = axial(face_response, ordinary_response);
        let cause = match (long, response) {
            (Some(long), Some(response))
                if crate::rc::design_axial_for_mechanism(long, response, 1.0).is_finite() =>
            {
                end_axials[side] = [long, response];
                continue;
            }
            (None, _) => "柱端の重力参照軸力が不足、重複または非有限です",
            (_, None) => "柱端の応答軸力が不足、重複または非有限です",
            _ => "柱端の設計軸力が非有限です",
        };
        axial_issue = combine_incomplete_reasons(axial_issue, Some(&format!("{name}: {cause}")));
    }
    if let Some(reason) = height_issue {
        let reason = format!("内法高さを確認できません。{reason}");
        let may_use_qd2 = axial_issue.is_none();
        return held(
            combine_incomplete_reasons(Some(reason), axial_issue.as_deref()).unwrap(),
            may_use_qd2,
        );
    }
    let positions = ends.map(|end: Result<Option<RcColumnGirderFace>, String>| {
        end.unwrap().map(|face| face.position_mm)
    });
    let height_mm = positions[1].unwrap_or(length_mm) - positions[0].unwrap_or(0.0);
    if !height_mm.is_finite() || height_mm <= 0.0 {
        return held("有限で正の内法高さを持つ柱区間が成立しません".into(), false);
    }
    if let Some(reason) = axial_issue {
        return held(reason, false);
    }
    Input::Ready {
        height_mm,
        end_axials,
    }
}
