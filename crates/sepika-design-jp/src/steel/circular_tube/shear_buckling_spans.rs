use crate::MemberForcesAt;
use sepika_core::dof::Dof;
use sepika_core::geom::vec3;
use sepika_core::ids::{LoadCaseId, NodeId};
use sepika_core::model::{ElementData, ElementKind, LoadSource, MemberLoadKind, Model};
use sepika_element::frame::member_load::{
    frame_point_load_right_forces, member_load_direction_in_frame,
};
use sepika_element::transform::LocalFrame;
use sepika_solver::common::member_response::StaticMemberLoads;

const UNKNOWN_SPAN: &str = "せん断座屈長さを定める実際の荷重点・反力点の組を特定できません";

pub(crate) struct ShearBucklingSpans {
    length_mm: f64,
    load_points_mm: Vec<f64>,
    interior_point_jumps_n: Vec<(f64, [f64; 2])>,
    distributed_load_intervals_mm: Vec<[f64; 2]>,
    unverified_auto_points_mm: Vec<f64>,
}

impl ShearBucklingSpans {
    pub(crate) fn resolve(
        model: &Model,
        elem: &ElementData,
        loads: &StaticMemberLoads<'_>,
        terms: &[(LoadCaseId, f64)],
    ) -> Result<Self, &'static str> {
        let &[i, j] = elem.nodes.as_slice() else {
            return Err(UNKNOWN_SPAN);
        };
        let ni = model.node(i).ok_or(UNKNOWN_SPAN)?;
        let nj = model.node(j).ok_or(UNKNOWN_SPAN)?;
        let ends = model
            .primary_frame_axis_ends(elem)
            .map_err(|_| UNKNOWN_SPAN)?
            .unwrap_or([ni.coord, nj.coord]);
        let length_mm = vec3::dist(ends[0], ends[1]);
        let frame = LocalFrame::from_nodes(ends[0], ends[1], elem.local_axis.ref_vector)
            .map_err(|_| UNKNOWN_SPAN)?;

        let mut end_loads = [[0.0; 3]; 2];
        for &(id, factor) in terms {
            let case = model.load_case(id).ok_or(UNKNOWN_SPAN)?;
            if factor == 0.0 {
                continue;
            }
            for load in &case.nodal {
                let Some(side) = [i, j].iter().position(|&node| node == load.node) else {
                    continue;
                };
                let [fx, fy, fz, _, _, _] = load.values;
                let force_n = [fx, fy, fz].map(|value| factor * value);
                if !force_n.into_iter().all(f64::is_finite) {
                    return Err(UNKNOWN_SPAN);
                }
                match load.source {
                    LoadSource::Manual => {
                        for (sum, force) in end_loads[side].iter_mut().zip(force_n) {
                            *sum += force;
                        }
                    }
                    LoadSource::Auto | LoadSource::WallSelfWeight => {
                        let [_, qy, qz] = member_load_direction_in_frame(force_n, &frame);
                        if qy != 0.0 || qz != 0.0 {
                            return Err("自動生成の横等価節点力から元の荷重分布を特定できず、せん断座屈長さは未算定です");
                        }
                    }
                    LoadSource::SeismicAi(_) => {}
                }
            }
        }
        if !end_loads.into_iter().flatten().all(f64::is_finite) {
            return Err(UNKNOWN_SPAN);
        }

        let member_loads = loads.for_member(elem.id);
        let mut point_candidates = Vec::new();
        let mut distributed_load_intervals_mm = Vec::new();
        let mut unverified_auto_points_mm = Vec::new();
        for &(_, load) in member_loads {
            load.validate_direction().map_err(|_| UNKNOWN_SPAN)?;
            let [_, y, z] = member_load_direction_in_frame(load.dir, &frame);
            if y == 0.0 && z == 0.0 {
                continue;
            }
            match load.kind {
                MemberLoadKind::Point { a, p } => {
                    if !p.is_finite() || !(0.0..=length_mm).contains(&a) {
                        return Err(UNKNOWN_SPAN);
                    }
                    if p == 0.0 {
                        continue;
                    }
                    if load.source == LoadSource::Manual {
                        point_candidates.push(a);
                    } else {
                        unverified_auto_points_mm.push(a);
                    }
                }
                MemberLoadKind::Distributed { a, b, w1, w2 } => {
                    if ![w1, w2].into_iter().all(f64::is_finite)
                        || !(0.0..=length_mm).contains(&a)
                        || !(a..=length_mm).contains(&b)
                    {
                        return Err(UNKNOWN_SPAN);
                    }
                    if a < b && (w1 != 0.0 || w2 != 0.0) {
                        distributed_load_intervals_mm.push([a, b]);
                    }
                }
            }
        }
        point_candidates.sort_by(f64::total_cmp);
        point_candidates.dedup();
        let mut load_points_mm = Vec::new();
        let mut interior_point_jumps_n = Vec::new();
        for point_mm in point_candidates {
            let right = frame_point_load_right_forces(
                &frame,
                point_mm,
                member_loads
                    .iter()
                    .copied()
                    .filter(|(_, load)| load.source == LoadSource::Manual),
                [Some(0.0); 6],
            )?;
            let Some([_, Some(dqy), Some(dqz), _, _, _]) = right else {
                continue;
            };
            if [dqy, dqz] != [0.0; 2] {
                load_points_mm.push(point_mm);
                if point_mm > 0.0 && point_mm < length_mm {
                    interior_point_jumps_n.push((point_mm, [dqy, dqz]));
                }
            }
        }
        for (side, node) in [ni, nj].into_iter().enumerate() {
            let end_mm = [0.0, length_mm][side];
            let Some(transverse_joint) = connected_transfer_end(model, elem, node.id, &frame)
            else {
                load_points_mm.retain(|&point_mm| point_mm != end_mm);
                continue;
            };
            let transverse = member_load_direction_in_frame(end_loads[side], &frame);
            let support = [Dof::Ux, Dof::Uy, Dof::Uz]
                .into_iter()
                .enumerate()
                .any(|(axis, dof)| {
                    let constrained = node.restraint.is_fixed(dof)
                        || node
                            .support_spring
                            .is_some_and(|spring| spring[axis].is_finite() && spring[axis] > 0.0);
                    constrained && (frame.rot[1][axis] != 0.0 || frame.rot[2][axis] != 0.0)
                });
            if support || transverse[1] != 0.0 || transverse[2] != 0.0 || transverse_joint {
                load_points_mm.push(end_mm);
            }
        }
        load_points_mm.sort_by(f64::total_cmp);
        load_points_mm.dedup();
        Ok(Self {
            length_mm,
            load_points_mm,
            interior_point_jumps_n,
            distributed_load_intervals_mm,
            unverified_auto_points_mm,
        })
    }

    pub(crate) fn length_at(
        &self,
        forces: &MemberForcesAt,
        uses_right: bool,
    ) -> Result<f64, &'static str> {
        let pos = forces.position();
        if !(0.0..=1.0).contains(&pos) {
            return Err(UNKNOWN_SPAN);
        }
        let station_mm = pos * self.length_mm;
        let right = self.load_points_mm.partition_point(|&point_mm| {
            point_mm < station_mm
                || ((pos == 0.0 || (pos != 1.0 && uses_right)) && point_mm == station_mm)
        });
        let left = right.checked_sub(1).ok_or(UNKNOWN_SPAN)?;
        let from_mm = self.load_points_mm[left];
        let to_mm = self
            .load_points_mm
            .get(right)
            .copied()
            .ok_or(UNKNOWN_SPAN)?;
        if self
            .unverified_auto_points_mm
            .iter()
            .any(|point_mm| (from_mm..=to_mm).contains(point_mm))
        {
            return Err("対象区間に由来を特定できない自動生成の横集中荷重があり、せん断座屈長さは未算定です");
        }
        if self
            .distributed_load_intervals_mm
            .iter()
            .any(|&[a, b]| a < to_mm && from_mm < b)
        {
            return Err("対象区間に横分布荷重があり、せん断座屈長さを特定できません");
        }
        if !self.transverse_interval_verified(forces, [from_mm, to_mm]) {
            return Err(
                "集中荷重点を越えるせん断の伝達範囲を確定できず、せん断座屈長さを特定できません",
            );
        }
        Ok(to_mm - from_mm)
    }

    fn transverse_interval_verified(&self, forces: &MemberForcesAt, ends_mm: [f64; 2]) -> bool {
        let Some((qy, qz)) = forces.qy.zip(forces.qz) else {
            return false;
        };
        let one_point_between_end_transfers = self.interior_point_jumps_n.len() == 1
            && self.distributed_load_intervals_mm.is_empty()
            && self.unverified_auto_points_mm.is_empty()
            && self.load_points_mm.first() == Some(&0.0)
            && self.load_points_mm.last() == Some(&self.length_mm);
        ends_mm.into_iter().zip([-1.0, 1.0]).all(|(end_mm, sign)| {
            let Some((_, [dqy, dqz])) = self
                .interior_point_jumps_n
                .iter()
                .find(|(point, _)| *point == end_mm)
            else {
                return true;
            };
            let inside = [qy, qz];
            let outside = [qy + sign * dqy, qz + sign * dqz];
            if outside == [0.0; 2] {
                return true;
            }
            // 符号が反転しても、両端の伝達点と単独の荷重点が揃う場合だけ区間を分ける。
            one_point_between_end_transfers && opposite_on_same_axis(inside, outside)
        })
    }
}

fn opposite_on_same_axis(inside: [f64; 2], outside: [f64; 2]) -> bool {
    let qi = inside[0].hypot(inside[1]);
    let qo = outside[0].hypot(outside[1]);
    if !(qi > 0.0 && qo > 0.0 && qi.is_finite() && qo.is_finite()) {
        return false;
    }
    let [iy, iz] = inside.map(|q| q / qi);
    let [oy, oz] = outside.map(|q| q / qo);
    iy * oy + iz * oz < 0.0 && (iy * oz - iz * oy).abs() <= 32.0 * f64::EPSILON
}

fn connected_transfer_end(
    model: &Model,
    elem: &ElementData,
    node: NodeId,
    frame: &LocalFrame,
) -> Option<bool> {
    // 同じ軸上に鋼管が続く場合、解析要素の境界だけで実際の伝達点とは判断できない。
    let mut transverse_joint = false;
    for other in model.elements.iter().filter(|other| {
        other.id != elem.id
            && other.nodes.contains(&node)
            && matches!(other.kind, ElementKind::Beam | ElementKind::Brace { .. })
            && !model.generated_wall_origins.contains_key(&other.id)
    }) {
        let ends = model.primary_frame_axis_ends(other).ok()?;
        let ends = ends.or_else(|| {
            let &[i, j] = other.nodes.as_slice() else {
                return None;
            };
            Some([model.node(i)?.coord, model.node(j)?.coord])
        });
        let [i, j] = ends?;
        let direction = vec3::unit_from(i, j)?;
        let sine = vec3::norm(vec3::cross(direction, frame.rot[0]));
        if !sine.is_finite() || sine <= 32.0 * f64::EPSILON {
            return None;
        }
        transverse_joint = true;
    }
    Some(transverse_joint)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn central_point_load() -> ShearBucklingSpans {
        ShearBucklingSpans {
            length_mm: 3000.0,
            load_points_mm: vec![0.0, 1500.0, 3000.0],
            interior_point_jumps_n: vec![(1500.0, [-100_000.0, 0.0])],
            distributed_load_intervals_mm: Vec::new(),
            unverified_auto_points_mm: Vec::new(),
        }
    }

    fn shear(pos: f64, qy: f64, qz: f64) -> MemberForcesAt {
        MemberForcesAt::from_local(pos, [0.0, qy, qz, 0.0, 0.0, 0.0]).unwrap()
    }

    #[test]
    fn circular_tube_span_follows_the_verified_side_of_a_point_load() {
        let mut spans = central_point_load();
        spans.load_points_mm[2] = 4000.0;
        spans.length_mm = 4000.0;
        assert_eq!(
            spans.length_at(&shear(0.375, 62_500.0, 0.0), false),
            Ok(1500.0)
        );
        assert_eq!(
            spans.length_at(&shear(0.375, -37_500.0, 0.0), true),
            Ok(2500.0)
        );
    }

    #[test]
    fn circular_tube_span_does_not_shorten_when_shear_continues_past_the_load() {
        let spans = central_point_load();
        assert!(spans.length_at(&shear(0.5, 150_000.0, 0.0), false).is_err());
        assert!(spans
            .length_at(&shear(0.5, 50_000.0, 25_000.0), false)
            .is_err());
    }

    #[test]
    fn circular_tube_span_requires_a_verified_pair_and_no_transverse_distribution() {
        let mut spans = central_point_load();
        spans.load_points_mm.pop();
        assert!(spans.length_at(&shear(0.5, 50_000.0, 0.0), false).is_err());
        assert_eq!(
            spans.length_at(&shear(0.5, 100_000.0, 0.0), false),
            Ok(1500.0)
        );
        assert!(spans.length_at(&shear(0.5, 50_000.0, 0.0), true).is_err());
        spans.distributed_load_intervals_mm.push([0.0, 250.0]);
        assert!(spans.length_at(&shear(0.5, 100_000.0, 0.0), false).is_err());
    }
}
