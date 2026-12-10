//! 鋼大梁の横補剛区間を定めるモデル幾何。

use std::collections::HashMap;

use crate::adjacency::NodeAdjacency;
use crate::dof::Dof;
use crate::geom::vec3::{cross, local_frame_axes};
use crate::ids::ElemId;
use crate::model::{ElementData, EndCondition, Model, SecondaryMemberKind, SupportMemberId};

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
    let translations = [Dof::Ux, Dof::Uy, Dof::Uz];
    let rotations = [Dof::Rx, Dof::Ry, Dof::Rz];
    let transfers_rotation = |end| match end {
        EndCondition::Fixed => true,
        EndCondition::Pinned => false,
        EndCondition::SemiRigid { k_theta } => k_theta.is_finite() && k_theta > 0.0,
    };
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
                        .is_some_and(|end| transfers_rotation(other.end_cond[end])))
        });
        let restraint = model.node(node).is_some_and(|node| {
            let offset_lever = cross(elem.end_offsets_mm[side], lateral);
            (0..3).all(|d| {
                (lateral[d] == 0.0 || node.restraint.is_fixed(translations[d]))
                    && (axis[d] == 0.0 && offset_lever[d] == 0.0
                        || node.restraint.is_fixed(rotations[d]))
            })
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
