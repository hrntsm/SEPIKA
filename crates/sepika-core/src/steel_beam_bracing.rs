//! 鋼大梁の横補剛区間を定めるモデル幾何。

use std::collections::HashMap;

use crate::adjacency::NodeAdjacency;
use crate::dof::Dof;
use crate::geom::vec3::{cross, local_frame_axes, sub};
use crate::ids::ElemId;
use crate::model::{ElementData, EndCondition, Model, Node, SecondaryMemberKind, SupportMemberId};

/// 横補剛から除外していない小梁の取付き位置を、大梁ID別の実材軸比で返す。
pub fn bracing_positions(model: &Model) -> HashMap<ElemId, Vec<f64>> {
    let mut by_girder = HashMap::<_, Vec<_>>::new();
    for beam in model
        .beams()
        .filter(|beam| beam.kind == SecondaryMemberKind::Beam)
    {
        let excluded = beam.lateral_bracing_exclusions.unwrap_or_default();
        for (anchor, excluded) in beam.ends.anchors().iter().zip(excluded) {
            let SupportMemberId::Primary(girder) = anchor.support else {
                continue;
            };
            if !excluded {
                by_girder.entry(girder).or_default().push(anchor.position);
            }
        }
    }
    by_girder
}

fn end_supports_exist(
    model: &Model,
    adjacent: &NodeAdjacency,
    elem: &ElementData,
    check_rotational_connections: bool,
) -> Result<(), String> {
    let [i, j] = model
        .primary_frame_axis_end_positions(elem)?
        .ok_or("鋼大梁の実材軸を確認できません")?;
    let [axis, _, lateral] = local_frame_axes(i, j, elem.local_axis.ref_vector)?;
    for (side, &node) in elem.nodes.iter().enumerate() {
        let end_name = ["i端", "j端"][side];
        if check_rotational_connections && !transfers_rotation(elem.end_cond[side]) {
            return Err(format!("鋼大梁の{end_name}は回転を解放した接合です"));
        }
        let frame_joint = adjacent.elements_at(model, node).any(|other| {
            other.id != elem.id
                && (!check_rotational_connections
                    || other
                        .nodes
                        .iter()
                        .take(2)
                        .position(|&endpoint| endpoint == node)
                        .is_some_and(|end| {
                            transfers_rotation(other.end_cond[end])
                                && far_end_has_restraint_or_connection(
                                    model,
                                    adjacent,
                                    other,
                                    end,
                                    [i, j][side],
                                    axis,
                                    lateral,
                                )
                        }))
        });
        let restraint = model.node(node).is_some_and(|node| {
            restrains_lateral_translation_and_torsion(
                node,
                elem.end_offsets_mm[side],
                axis,
                lateral,
            )
        });
        if !frame_joint && !restraint {
            if check_rotational_connections {
                return Err(format!(
                    "鋼大梁の{end_name}に回転を伝達できる柱・梁との接合または横移動・ねじれの拘束を確認できません"
                ));
            }
            return Err(format!(
                "鋼大梁の{end_name}に柱・梁との接合または横移動・ねじれの拘束を確認できません"
            ));
        }
    }
    Ok(())
}

fn transfers_rotation(end: EndCondition) -> bool {
    match end {
        EndCondition::Fixed => true,
        EndCondition::Pinned => false,
        EndCondition::SemiRigid { k_theta } => k_theta.is_finite() && k_theta > 0.0,
    }
}

fn restrains_lateral_translation_and_torsion(
    node: &Node,
    offset_mm: [f64; 3],
    axis: [f64; 3],
    lateral: [f64; 3],
) -> bool {
    let translations = [Dof::Ux, Dof::Uy, Dof::Uz];
    let rotations = [Dof::Rx, Dof::Ry, Dof::Rz];
    let offset_lever = cross(offset_mm, lateral);
    (0..3).all(|d| {
        (lateral[d] == 0.0 || node.restraint.is_fixed(translations[d]))
            && (axis[d] == 0.0 && offset_lever[d] == 0.0 || node.restraint.is_fixed(rotations[d]))
    })
}

fn far_end_has_restraint_or_connection(
    model: &Model,
    adjacent: &NodeAdjacency,
    member: &ElementData,
    end: usize,
    supported_end_mm: [f64; 3],
    axis: [f64; 3],
    lateral: [f64; 3],
) -> bool {
    let far = 1 - end;
    let Some(&far_id) = member.nodes.get(far) else {
        return false;
    };
    // 自由端で終わる延長材は、接合部の横移動とねじれに剛体変位で追従できる。
    model.node(far_id).is_some_and(|node| {
        (member.end_cond[far] == EndCondition::Fixed
            && restrains_lateral_translation_and_torsion(
                node,
                sub(supported_end_mm, node.coord),
                axis,
                lateral,
            ))
            || adjacent
                .elements_at(model, far_id)
                .any(|other| other.id != member.id)
    })
}

/// 支持を確認した実材軸端と採用する小梁取付きを、i端起点 [mm] の昇順で返す。
pub fn bracing_boundaries_mm(
    model: &Model,
    adjacent: &NodeAdjacency,
    elem: &ElementData,
    positions: &[f64],
    length_mm: f64,
) -> Result<Vec<f64>, String> {
    end_supports_exist(model, adjacent, elem, false)?;
    ordered_boundaries_mm(positions, length_mm)
}

/// 増分解析の横座屈照査に用いる補剛境界 [mm]。実材端で回転を伝達できる接合を確認する。
pub fn pushover_bracing_boundaries_mm(
    model: &Model,
    adjacent: &NodeAdjacency,
    elem: &ElementData,
    positions: &[f64],
    length_mm: f64,
) -> Result<Vec<f64>, String> {
    end_supports_exist(model, adjacent, elem, true)?;
    ordered_boundaries_mm(positions, length_mm)
}

fn ordered_boundaries_mm(positions: &[f64], length_mm: f64) -> Result<Vec<f64>, String> {
    if !length_mm.is_finite() || length_mm <= 1e-9 {
        return Err("鋼大梁の実材軸長が有限な正値でありません".into());
    }
    let mut boundaries = vec![0.0, length_mm];
    for &position in positions {
        if !(0.0..=1.0).contains(&position) {
            return Err("小梁の取付き位置を鋼大梁の実材軸上に確認できません".into());
        }
        if position > 0.0 && position < 1.0 {
            boundaries.push(position * length_mm);
        }
    }
    boundaries.sort_by(f64::total_cmp);
    boundaries.dedup();
    if boundaries.windows(2).any(|w| w[1] - w[0] <= 1e-9) {
        return Err("鋼大梁の隣接する補剛位置を正の長さの区間として区別できません".into());
    }
    Ok(boundaries)
}
