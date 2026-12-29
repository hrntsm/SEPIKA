use std::collections::HashMap;

use sepika_core::face_distance::RcColumnGirderFaces;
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
    let mut end_issue = None;
    for (side, name) in ["i端", "j端"].into_iter().enumerate() {
        let Some(sec) =
            model.member_section_at(elem, sepika_core::model::MemberPosition::end(side))
        else {
            continue;
        };
        let Some(main) = sec
            .rebar_material
            .and_then(|id| model.materials.get(id.index()))
        else {
            continue;
        };
        if main.supports_approved_rebar_input()
            && crate::material_strength::registered_main_rebar_fy(main).is_none()
        {
            end_issue = combine_incomplete_reasons(
                end_issue,
                Some(&format!(
                    "{name}の断面「{}」の主筋「{}」の降伏強度 Fy を正の有限値として確認できません",
                    sec.name, main.name
                )),
            );
        }
    }
    let height_hold = |reason: String, issue: Option<String>| match issue {
        Some(end) => held(format!("{reason}。{end}"), false),
        None => held(reason, true),
    };
    if let Some(wall) = connected_wall {
        return height_hold(
            format!(
                "柱に接続する壁版 ID {} の付け根位置を確認できないため、内法高さを確認できません",
                wall.0
            ),
            end_issue,
        );
    }
    let ends = crate::rc::rc_column_end_faces(elem, length_mm, geometry);
    let mut end_axials = [[0.0; 2]; 2];
    let mut height_issue = None;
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
            end_issue = combine_incomplete_reasons(
                end_issue,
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
        end_issue = combine_incomplete_reasons(end_issue, Some(&format!("{name}: {cause}")));
    }
    if let Some(reason) = height_issue {
        let reason = format!("内法高さを確認できません。{reason}");
        return height_hold(reason, end_issue);
    }
    let height_mm = match crate::rc::rc_column_height_from_ends(length_mm, &ends) {
        Ok(height_mm) => height_mm,
        Err(reason) => return held(reason, false),
    };
    if let Some(reason) = end_issue {
        return held(reason, false);
    }
    Input::Ready {
        height_mm,
        end_axials,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_core::face_distance::RcColumnGirderFace;
    use sepika_core::ids::NodeId;
    use sepika_core::model::{EndCondition, ForceRegime, LocalAxis, RigidZone};

    #[test]
    fn nonpositive_clear_height_keeps_only_height_reason_even_if_axial_forces_are_missing() {
        let model = Model::default();
        let elem = ElementData {
            id: ElemId(0),
            kind: sepika_core::model::ElementKind::Beam,
            nodes: [NodeId(0), NodeId(1)].into_iter().collect(),
            section: None,
            local_axis: LocalAxis {
                ref_vector: [0.0, 0.0, 1.0],
            },
            end_cond: [EndCondition::Fixed, EndCondition::Fixed],
            force_regime: ForceRegime::default(),
            rigid_zone: RigidZone::default(),
            end_offsets_mm: [[0.0; 3]; 2],
            plastic_zone: None,
            spring: None,
        };
        let face = RcColumnGirderFace {
            position_mm: 600.0,
            length_mm: 1000.0,
        };
        let faces = RcColumnGirderFaces {
            ends: [Some(Ok(face)), Some(Ok(face))],
            has_positive_span: true,
            outer_mm: [None, None],
            h_girders: Default::default(),
        };
        let empty = FaceResponses::new();
        let input = input(
            &model,
            &elem,
            1000.0,
            Some(&faces),
            None,
            None,
            None,
            &empty,
            &empty,
        );
        let Input::Held {
            reason,
            may_use_qd2,
        } = input
        else {
            panic!("QD1 should be held");
        };
        assert!(!may_use_qd2);
        assert!(reason.contains("有限で正の内法高さ"), "{reason}");
        assert!(!reason.contains("軸力"), "{reason}");
    }
}
