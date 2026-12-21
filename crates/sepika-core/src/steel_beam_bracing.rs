//! 鋼大梁の横補剛区間を定めるモデル幾何。

use std::collections::{HashMap, HashSet, VecDeque};

use crate::adjacency::NodeAdjacency;
use crate::dof::{Dof, Dof6Mask};
use crate::geom::vec3::{cross, dot, local_frame_axes, norm, sub};
use crate::ids::{ElemId, NodeId};
use crate::model::{ElementData, EndCondition, Model, Node, SecondaryMemberKind, SupportMemberId};
use crate::model::{ElementKind, FrameSectionUse, Material, MaterialCategory, Section};
use crate::section_shape::SectionShape;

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
        let supported = if check_rotational_connections {
            has_rotational_support_path(model, adjacent, elem.id, node, [i, j][side], axis, lateral)
        } else {
            adjacent
                .elements_at(model, node)
                .any(|other| other.id != elem.id)
                || model.node(node).is_some_and(|node| {
                    restrains_lateral_translation_and_torsion(
                        node,
                        elem.end_offsets_mm[side],
                        axis,
                        lateral,
                    )
                })
        };
        if !supported {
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

/// 他の骨組部材に接続しない自由端と、横移動・ねじれを拘束できる剛接端を持つ大梁。
pub fn restrained_cantilever(model: &Model, adjacent: &NodeAdjacency, elem: &ElementData) -> bool {
    let Ok(Some(points)) = model.primary_frame_axis_end_positions(elem) else {
        return false;
    };
    let Ok([axis, _, lateral]) = local_frame_axes(points[0], points[1], elem.local_axis.ref_vector)
    else {
        return false;
    };
    (0..2).any(|root| {
        let tip = elem.nodes[1 - root];
        elem.end_cond[root] == EndCondition::Fixed
            && model
                .node(tip)
                .is_some_and(|n| n.restraint == Dof6Mask::FREE && n.support_spring.is_none())
            && !adjacent.elements_at(model, tip).any(|e| e.id != elem.id)
            && has_rotational_support_path(
                model,
                adjacent,
                elem.id,
                elem.nodes[root],
                points[root],
                axis,
                lateral,
            )
            && has_rotational_support_path(
                model,
                adjacent,
                elem.id,
                elem.nodes[root],
                points[root],
                lateral,
                axis,
            )
    })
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

fn has_rotational_support_path(
    model: &Model,
    adjacent: &NodeAdjacency,
    girder_id: ElemId,
    start_id: NodeId,
    supported_end_mm: [f64; 3],
    axis: [f64; 3],
    lateral: [f64; 3],
) -> bool {
    let mut visited = HashSet::<(NodeId, bool)>::new();
    let mut pending = VecDeque::from([(start_id, EndCondition::Fixed, false)]);
    let mut translation_supports = [None; 2];
    // 照査する梁まで経路に含めると、片持梁が自身の固定端で支持されたことになる。
    while let Some((node_id, connection, at_node)) = pending.pop_front() {
        let Some(node) = model.node(node_id) else {
            continue;
        };
        let rotation_continuous = transfers_rotation(connection);
        if (at_node || rotation_continuous)
            && node.restraint.0 & Dof6Mask::PINNED.0 == Dof6Mask::PINNED.0
            && translation_supports_restraint(
                &mut translation_supports,
                node.coord,
                supported_end_mm,
                axis,
                lateral,
            )
        {
            return true;
        }
        let fixed = connection == EndCondition::Fixed;
        if !rotation_continuous || !visited.insert((node_id, fixed)) {
            continue;
        }
        if fixed
            && restrains_lateral_translation_and_torsion(
                node,
                sub(supported_end_mm, node.coord),
                axis,
                lateral,
            )
        {
            return true;
        }
        pending.extend(
            adjacent
                .elements_at(model, node_id)
                .filter(|other| other.id != girder_id)
                .filter_map(|other| {
                    let [i, j, ..] = *other.nodes.as_slice() else {
                        return None;
                    };
                    let [near, far] = if i == node_id { [0, 1] } else { [1, 0] };
                    let nodes = [i, j];
                    transfers_rotation(other.end_cond[near]).then_some((
                        nodes[far],
                        other.end_cond[far],
                        other.end_offsets_mm[far] == [0.0; 3],
                    ))
                }),
        );
    }
    false
}

fn translation_supports_restraint(
    supports: &mut [Option<[f64; 3]>; 2],
    support_mm: [f64; 3],
    supported_end_mm: [f64; 3],
    axis: [f64; 3],
    lateral: [f64; 3],
) -> bool {
    let Some(first_mm) = supports[0] else {
        supports[0] = Some(support_mm);
        return false;
    };
    let spacing_mm = sub(support_mm, first_mm);
    let length_mm = norm(spacing_mm);
    if length_mm <= 1e-9 {
        return false;
    }
    let support_axis = spacing_mm.map(|value| value / length_mm);
    if let Some(second_mm) = supports[1] {
        let first_axis = sub(second_mm, first_mm);
        if norm(cross(first_axis, support_axis)) > 1e-10 * norm(first_axis) {
            return true;
        }
    } else {
        supports[1] = Some(support_mm);
    }
    // 二つの並進支点だけでは、両支点を結ぶ直線まわりの剛体回転が拘束されない。
    let lever_mm = sub(supported_end_mm, first_mm);
    dot(support_axis, axis).abs() <= 1e-10
        && dot(cross(support_axis, lever_mm), lateral).abs() <= 1e-10 * norm(lever_mm).max(1.0)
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

fn positive(value: f64, name: &str) -> Result<(), String> {
    if !value.is_finite() || value <= 0.0 {
        Err(format!("{name}が非有限または正値でありません"))
    } else {
        Ok(())
    }
}

fn explicit_use(model: &Model, elem: &ElementData, usage: FrameSectionUse) -> bool {
    model
        .element_section(elem)
        .is_some_and(|s| Some(s.id) == elem.section && s.frame_use == Some(usage))
}

fn column_at(model: &Model, node: NodeId) -> bool {
    model.elements.iter().any(|e| {
        matches!(e.kind, ElementKind::Beam)
            && e.nodes.len() == 2
            && e.nodes.contains(&node)
            && explicit_use(model, e, FrameSectionUse::Column)
            && model.member_length(e).is_finite()
            && model.member_length(e) > 0.0
    })
}

fn validate_uniform_span(model: &Model, e: &ElementData) -> Result<(), String> {
    let elem_id = e.id;
    if !matches!(e.kind, ElementKind::Beam)
        || e.nodes.len() != 2
        || !explicit_use(model, e, FrameSectionUse::Girder)
    {
        return Err(format!("要素{}は明示した2節点大梁でありません", elem_id.0));
    }
    if e.end_cond != [EndCondition::Fixed; 2] {
        return Err("柱間両外端Fixed/Fixed以外は対象外です".into());
    }
    for &id in &e.nodes {
        let node = model
            .node(id)
            .filter(|n| n.id == id)
            .ok_or("節点IDが欠落しています")?;
        if !node.coord.iter().all(|v| v.is_finite()) {
            return Err("節点座標が非有限です".into());
        }
        if !column_at(model, id) {
            return Err("柱間両外端の同一NodeIdへの明示Column接続が未確認です".into());
        }
    }
    positive(model.member_length(e), "節点間L")?;
    Ok(())
}

/// 柱間大梁の実材軸長 [mm]、必要箇所数、弱軸細長比を返す。
pub fn uniform_requirement(model: &Model, e: &ElementData) -> Result<(f64, u32, f64), String> {
    validate_uniform_span(model, e)?;
    let elem_id = e.id;
    let [start, end] = model
        .primary_frame_axis_ends(e)?
        .ok_or_else(|| format!("要素{}の大梁実材軸を解決できません", elem_id.0))?;
    let length = crate::geom::vec3::dist(start, end);
    positive(length, "柱間全長L")?;
    let sec = model.element_section(e).ok_or("断面が欠落しています")?;
    sec.ensure_properties_resolved()?;
    let mat = model.element_material(e).ok_or("材料が欠落しています")?;
    let (required_count, lambda_y) = required_uniform_braces(length, sec, mat)
        .map_err(|reason| format!("要素{}: {reason}", elem_id.0))?;
    Ok((length, required_count, lambda_y))
}

fn class_coefficient(name: &str) -> Result<f64, String> {
    match name.trim().to_ascii_uppercase().as_str() {
        "SS400" | "SN400" | "SN400A" | "SN400B" | "SN400C" | "SM400" | "SM400A" | "SM400B"
        | "SM400C" => Ok(170.0),
        "SS490" | "SN490" | "SN490B" | "SN490C" | "SM490" | "SM490A" | "SM490B" | "SM490C"
        | "SM490YA" | "SM490YB" => Ok(130.0),
        _ => Err(format!("材種{name}は400/490級の明示対象外です")),
    }
}

/// 400・490級H形鋼大梁の全長 [mm] から必要均等補剛数と弱軸細長比を返す。
pub fn required_uniform_braces(
    length: f64,
    sec: &Section,
    mat: &Material,
) -> Result<(u32, f64), String> {
    if crate::material_grade::steel_grade_base(&mat.name).is_some() {
        let thickness_mm = crate::material_grade::steel_product_thicknesses(sec)
            .into_iter()
            .flatten()
            .reduce(f64::max);
        if let Some(reason) =
            thickness_mm.and_then(|t| crate::material_grade::steel_f_value_issue(&mat.name, t))
        {
            return Err(reason);
        }
    }
    let coefficient = class_coefficient(&mat.name)?;
    if mat.category != MaterialCategory::Steel || sec.frame_use != Some(FrameSectionUse::Girder) {
        return Err("明示した鋼材・大梁用途が必要です".into());
    }
    let Some(SectionShape::SteelH {
        height,
        width,
        web_thick,
        flange_thick,
        root_r,
    }) = sec.shape.as_ref()
    else {
        return Err("明示SteelH断面以外は対象外です".into());
    };
    for (v, name) in [
        (*height, "H高さ"),
        (*width, "H幅"),
        (*web_thick, "Hウェブ厚"),
        (*flange_thick, "Hフランジ厚"),
        (sec.area, "A"),
        (sec.iz, "Iz"),
        (sec.iy, "Iy"),
        (length, "L"),
        (mat.young, "E"),
    ] {
        positive(v, name)?;
    }
    if 2.0 * flange_thick >= *height || web_thick >= width || sec.iz > sec.iy {
        return Err("H寸法または弱軸Iz規約が不整合です".into());
    }
    if root_r.is_some_and(|r| {
        !r.is_finite()
            || r < 0.0
            || 2.0 * r > height - 2.0 * flange_thick
            || 2.0 * r > width - web_thick
    }) {
        return Err("Hフィレット寸法が不正です".into());
    }

    crate::material_grade::resolve_steel_section_f(sec, Some(mat))?;
    let radius_sq = sec.iz / sec.area;
    positive(radius_sq, "Iz/A")?;
    let radius = radius_sq.sqrt();
    positive(radius, "弱軸二次半径")?;
    let lambda = length / radius;
    positive(lambda, "λy")?;
    let n = ((lambda - coefficient) / 20.0).max(0.0).ceil();
    if !n.is_finite() || n > u32::MAX as f64 {
        return Err("必要数が整数上限を超えます".into());
    }
    Ok((n as u32, lambda))
}

#[derive(Clone, Debug, PartialEq)]
pub struct UniformBracing {
    pub required: u32,
    pub provided: usize,
    pub lambda_y: f64,
    pub evenly_spaced: bool,
}

impl UniformBracing {
    pub fn satisfied(&self) -> bool {
        self.provided >= self.required as usize && self.evenly_spaced
    }
}

/// 実材軸端を含む取付位置 [mm] を対象とする。補剛材の強度・剛性は別途確認する。
pub fn check_uniform_bracing(
    model: &Model,
    elem: &ElementData,
    bounds_mm: &[f64],
) -> Result<UniformBracing, String> {
    let (length_mm, required, lambda_y) = uniform_requirement(model, elem)?;
    if bounds_mm
        .last()
        .is_none_or(|x| (x - length_mm).abs() > 1e-6)
    {
        return Err("補剛区間と大梁の全長が一致しません".into());
    }
    uniform_layout(required, lambda_y, bounds_mm)
}

fn uniform_layout(
    required: u32,
    lambda_y: f64,
    bounds_mm: &[f64],
) -> Result<UniformBracing, String> {
    if bounds_mm.len() < 2
        || bounds_mm[0] != 0.
        || !bounds_mm
            .windows(2)
            .all(|w| w[1].is_finite() && w[1] > w[0])
    {
        return Err("横補剛位置が不正です".into());
    }
    let provided = bounds_mm.len() - 2;
    let interval_mm = bounds_mm[provided + 1] / (provided + 1) as f64;
    let evenly_spaced = required == 0
        || bounds_mm
            .iter()
            .enumerate()
            .all(|(i, x)| (x - i as f64 * interval_mm).abs() <= 1e-6);
    Ok(UniformBracing {
        required,
        provided,
        lambda_y,
        evenly_spaced,
    })
}

#[cfg(test)]
mod uniform_tests {
    use super::*;
    #[test]
    fn required_braces_must_be_at_uniform_positions() {
        assert!(uniform_layout(1, 174., &[0., 2450., 4900.])
            .unwrap()
            .satisfied());
        assert!(!uniform_layout(1, 174., &[0., 2400., 4900.])
            .unwrap()
            .satisfied());
        assert!(!uniform_layout(2, 205., &[0., 2450., 4900.])
            .unwrap()
            .satisfied());
        assert!(uniform_layout(0, 150., &[0., 1300., 4900.])
            .unwrap()
            .satisfied());
    }
}
