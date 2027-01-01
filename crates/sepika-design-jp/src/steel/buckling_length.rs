use sepika_core::geom::vec3::{dist, dot, local_frame_axes};
use sepika_core::{
    dof::Dof6Mask,
    ids::NodeId,
    model::{Constraint, ElementData, ElementKind, EndCondition, Model, Node},
};

/// 理想支持条件が確定する場合の座屈長さ係数と両端横補剛の有無。
pub fn ideal_buckling_conditions(model: &Model, elem: &ElementData) -> Option<(f64, bool)> {
    if model
        .post_restraints(elem.id)
        .is_some_and(|ends| ends != [[true; 6]; 2])
    {
        return None;
    }
    let [i_id, j_id] = *elem.nodes.as_slice() else {
        return None;
    };
    let i = model.node(i_id)?;
    let j = model.node(j_id)?;
    let fixed_translations = |mask: Dof6Mask| mask.0 & Dof6Mask::PINNED.0 == Dof6Mask::PINNED.0;
    let restrained = [i, j].map(|node| fixed_translations(node.restraint));
    if model.column_base_springs(elem).is_some() {
        return None;
    }
    let rigid_connections = (0..2).all(|side| {
        (1..3).all(|axis| model.rotation_condition(elem, side, axis) == EndCondition::Fixed)
    });
    if elem.end_offsets_mm != [[0.0; 3]; 2]
        || model.analysis_rigid_zone(elem).panel_offset_i != 0.0
        || model.analysis_rigid_zone(elem).panel_offset_j != 0.0
    {
        return None;
    }
    if restrained == [true; 2] {
        let fully_fixed =
            i.restraint == Dof6Mask::FIXED && j.restraint == Dof6Mask::FIXED && rigid_connections;
        return Some((if fully_fixed { 0.5 } else { 1.0 }, fully_fixed));
    }
    if !rigid_connections {
        return None;
    }
    let free_end = |id: NodeId| {
        let node = model.node(id).expect("柱の節点を確認済み");
        node.restraint.0 & Dof6Mask::PINNED.0 == 0
            && node.support_spring.is_none()
            && !model.elements.iter().any(|other| {
                other.id != elem.id
                    && other.kind != ElementKind::PanelZone
                    && other.nodes.contains(&id)
            })
            && !model.constraints.iter().any(|constraint| match constraint {
                Constraint::RigidDiaphragm { master, slaves, .. }
                | Constraint::RigidLink { master, slaves, .. } => {
                    *master == id || slaves.contains(&id)
                }
                Constraint::Mpc { master, terms } => {
                    *master == id || terms.iter().any(|term| term.0 == id)
                }
            })
    };
    if (i.restraint == Dof6Mask::FIXED && free_end(j_id))
        || (j.restraint == Dof6Mask::FIXED && free_end(i_id))
    {
        return Some((2.0, false));
    }
    None
}

/// 強軸・弱軸の順の柱座屈長さ \[mm\]。直接指定を優先し、拘束が不明な軸は None。
pub fn column_buckling_lengths_mm(
    model: &Model,
    elem: &ElementData,
    direct: [Option<f64>; 2],
) -> [Option<f64>; 2] {
    let ideal = ideal_buckling_conditions(model, elem);
    std::array::from_fn(|axis| {
        if let Some(mm) = direct[axis] {
            return (mm.is_finite() && mm > 0.).then_some(mm);
        }
        if model
            .post_restraints(elem.id)
            .is_some_and(|ends| ends != [[true; 6]; 2])
        {
            return None;
        }
        let (axes, l_mm) = geometry(model, elem)?;
        if let Some((k, _)) = ideal {
            return Some(k * l_mm);
        }
        if axes[0][2].abs() < 1. - EPS {
            return None;
        }
        let normal = axes[2 - axis];
        let ei_l = rigidity(model, elem, axes, normal, l_mm)?;
        let end = |i: usize| joint_restraint(model, elem, i, normal, ei_l, 1 - axis);
        let k = sway_factor(end(0)?, end(1)?)?;
        (k * l_mm).is_finite().then_some(k * l_mm)
    })
}

const EPS: f64 = 1e-9;
fn geometry(model: &Model, e: &ElementData) -> Option<([[f64; 3]; 3], f64)> {
    let [a, b] = *e.nodes.as_slice() else {
        return None;
    };
    let (a, b) = (model.node(a)?.coord, model.node(b)?.coord);
    Some((
        local_frame_axes(a, b, e.local_axis.ref_vector).ok()?,
        dist(a, b),
    ))
}
fn rigidity(
    model: &Model,
    e: &ElementData,
    axes: [[f64; 3]; 3],
    normal: [f64; 3],
    l_mm: f64,
) -> Option<f64> {
    let sec = model.element_section(e)?;
    let moment = if dot(normal, axes[2]).abs() > 1. - EPS {
        sec.iy
    } else if dot(normal, axes[1]).abs() > 1. - EPS {
        sec.iz
    } else {
        return None;
    };
    let k = model.element_material(e)?.young * moment / l_mm;
    (k.is_finite() && k > 0.).then_some(k)
}

fn fixed_rotation(node: &Node, normal: [f64; 3]) -> bool {
    normal
        .iter()
        .enumerate()
        .all(|(i, n)| n.abs() < EPS || node.restraint.0 & (8 << i) != 0)
}

fn joint_restraint(
    model: &Model,
    column: &ElementData,
    i: usize,
    normal: [f64; 3],
    ei_l: f64,
    bending_axis: usize,
) -> Option<f64> {
    let node = model.node(column.nodes[i])?;
    let condition = model
        .column_base_springs(column)
        .filter(|(side, _)| *side == i)
        .map_or(
            model.rotation_condition(column, i, bending_axis + 1),
            |(_, k)| EndCondition::SemiRigid {
                k_theta: k.bending_nmm_rad[bending_axis],
            },
        );
    let spring = match condition {
        EndCondition::Pinned => return Some(0.),
        EndCondition::Fixed => f64::INFINITY,
        EndCondition::SemiRigid { k_theta } if k_theta.is_finite() && k_theta > 0. => {
            k_theta / ei_l
        }
        _ => return None,
    };
    if fixed_rotation(node, normal) {
        return Some(spring);
    }
    if node.support_spring.is_some() {
        return None;
    }
    let mut columns = ei_l;
    let mut beams = 0.;
    for e in model
        .elements
        .iter()
        .filter(|e| e.id != column.id && e.nodes.contains(&node.id))
    {
        if e.kind == ElementKind::PanelZone {
            continue;
        }
        if e.kind != ElementKind::Beam {
            return None;
        }
        let (axes, l_mm) = geometry(model, e)?;
        let near = usize::from(e.nodes[1] == node.id);
        let condition = |side| {
            let y = model.rotation_condition(e, side, 1);
            let z = model.rotation_condition(e, side, 2);
            if y == z || dot(axes[1], normal).abs() > 1. - EPS {
                Some(y)
            } else if dot(axes[2], normal).abs() > 1. - EPS {
                Some(z)
            } else {
                None
            }
        };
        if dot(axes[0], normal).abs() > 1. - EPS {
            continue;
        }
        if condition(near)? == EndCondition::Pinned
            && !model
                .column_base_springs(e)
                .is_some_and(|(side, _)| side == near)
        {
            continue;
        }
        if axes[0][2].abs() > 1. - EPS {
            columns += rigidity(model, e, axes, normal, l_mm)?;
            continue;
        }
        let parallel = dot(axes[0], normal).abs();
        if axes[0][2].abs() > EPS || parallel > EPS || condition(near)? != EndCondition::Fixed {
            return None;
        }
        let far = model.node(e.nodes[1 - near])?;
        // 床の面内拘束では張出し先端の鉛直変位を拘束できない。
        if far.restraint.0 & 4 == 0
            && !model.elements.iter().any(|other| {
                other.id != e.id
                    && other.kind == ElementKind::Beam
                    && other.nodes.contains(&far.id)
                    && geometry(model, other).is_some_and(|(ax, _)| ax[0][2].abs() > 1. - EPS)
            })
        {
            continue;
        }
        let factor = match condition(1 - near)? {
            EndCondition::Pinned => 0.5,
            EndCondition::Fixed if fixed_rotation(far, normal) => 2. / 3.,
            EndCondition::Fixed => 1.,
            _ => return None,
        };
        beams += factor * rigidity(model, e, axes, normal, l_mm)?;
    }
    let frame = 6. * beams / columns;
    Some(1. / (1. / frame + 1. / spring))
}

// a, b は各端の無次元回転拘束 6/G。位相で解き、tan の極とピン・固定端の特異点を避ける。
fn sway_factor(a: f64, b: f64) -> Option<f64> {
    if a + b == 0. || a.is_nan() || b.is_nan() {
        return None;
    }
    let mut lo = 0.;
    let mut hi = std::f64::consts::PI;
    for _ in 0..80 {
        let x = (lo + hi) * 0.5;
        if x < a.atan2(x) + b.atan2(x) {
            lo = x
        } else {
            hi = x
        }
    }
    (lo > 0.).then_some(std::f64::consts::PI / lo)
}

#[test]
fn 水平移動自由の線図例と理想端条件() {
    assert!((sway_factor(6. / 1.32, 6. / 2.26).unwrap() - 1.53).abs() < 0.005);
    assert!((sway_factor(0., 6.).unwrap() - 2.32787675916).abs() < 1e-8);
    assert_eq!(sway_factor(0., 0.), None);
    assert!((sway_factor(f64::INFINITY, 0.).unwrap() - 2.).abs() < 1e-12);
}
