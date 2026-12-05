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
const DIRECTION_TOLERANCE: f64 = 32.0 * f64::EPSILON;

pub(crate) struct ShearBucklingSpans {
    length_mm: f64,
    load_points_mm: Vec<f64>,
    interior_point_jumps_n: Vec<(f64, [f64; 2])>,
    distributed_load_intervals_mm: Vec<[f64; 2]>,
    unverified_auto_points_mm: Vec<f64>,
    end_support_directions: [Option<[[f64; 2]; 3]>; 2],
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
                if let LoadSource::SeismicAi(story) = load.source {
                    let [fx, fy, _, _, _, _] = load.values;
                    if (fx != 0.0 || fy != 0.0)
                        && model.diaphragms_of(story).any(|floor| {
                            floor.master == load.node
                                && [i, j].iter().any(|node| floor.slaves.contains(node))
                        })
                    {
                        return Err("剛床を介して受ける地震時の横等価節点力から実際の荷重点を特定できず、せん断座屈長さは未算定です");
                    }
                }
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
                    LoadSource::Auto | LoadSource::WallSelfWeight | LoadSource::SeismicAi(_) => {
                        let [_, qy, qz] = member_load_direction_in_frame(force_n, &frame);
                        if qy != 0.0 || qz != 0.0 {
                            return Err("自動生成の横等価節点力から実際の荷重点・元の荷重分布を特定できず、せん断座屈長さは未算定です");
                        }
                    }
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
        let mut end_support_directions = [None; 2];
        for (side, node) in [ni, nj].into_iter().enumerate() {
            let end_mm = [0.0, length_mm][side];
            let Some(transverse_joint) = connected_transfer_end(model, elem, node.id, &frame)
            else {
                load_points_mm.retain(|&point_mm| point_mm != end_mm);
                continue;
            };
            let transverse = member_load_direction_in_frame(end_loads[side], &frame);
            if transverse[1] != 0.0 || transverse[2] != 0.0 || transverse_joint {
                load_points_mm.push(end_mm);
            } else if !load_points_mm.contains(&end_mm) {
                let directions = std::array::from_fn(|axis| {
                    let dof = [Dof::Ux, Dof::Uy, Dof::Uz][axis];
                    let constrained = node.restraint.is_fixed(dof)
                        || node
                            .support_spring
                            .is_some_and(|spring| spring[axis].is_finite() && spring[axis] > 0.0);
                    if constrained {
                        [frame.rot[1][axis], frame.rot[2][axis]]
                    } else {
                        [0.0; 2]
                    }
                });
                if directions
                    .iter()
                    .copied()
                    .any(|dir| unit_transverse_direction(dir).is_some())
                {
                    load_points_mm.push(end_mm);
                    end_support_directions[side] = Some(directions);
                }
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
            end_support_directions,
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
        let [Some(qy), Some(qz)] = [forces.qy, forces.qz] else {
            return Err(UNKNOWN_SPAN);
        };
        let shear = [qy, qz];
        if ![from_mm, to_mm]
            .into_iter()
            .all(|end_mm| self.support_can_transfer(end_mm, shear))
        {
            return Err(
                "対象区間の反力点でせん断方向の拘束を確認できず、せん断座屈長さは未算定です",
            );
        }
        if !self.transverse_interval_verified(shear, [from_mm, to_mm]) {
            return Err(
                "集中荷重点を越えるせん断の伝達範囲を確定できず、せん断座屈長さを特定できません",
            );
        }
        Ok(to_mm - from_mm)
    }

    fn support_can_transfer(&self, end_mm: f64, shear: [f64; 2]) -> bool {
        [0.0, self.length_mm]
            .into_iter()
            .zip(self.end_support_directions)
            .find(|(point_mm, _)| *point_mm == end_mm)
            .and_then(|(_, directions)| directions)
            .is_none_or(|directions| supports_transverse_direction(directions, shear))
    }

    fn transverse_interval_verified(&self, shear: [f64; 2], ends_mm: [f64; 2]) -> bool {
        let one_point_between_end_transfers = self.interior_point_jumps_n.len() == 1
            && self.distributed_load_intervals_mm.is_empty()
            && self.unverified_auto_points_mm.is_empty()
            && self.load_points_mm.first() == Some(&0.0)
            && self.load_points_mm.last() == Some(&self.length_mm)
            && [0.0, self.length_mm]
                .into_iter()
                .all(|end_mm| self.support_can_transfer(end_mm, shear));
        ends_mm.into_iter().zip([-1.0, 1.0]).all(|(end_mm, sign)| {
            let Some((_, [dqy, dqz])) = self
                .interior_point_jumps_n
                .iter()
                .find(|(point, _)| *point == end_mm)
            else {
                return true;
            };
            let [qy, qz] = shear;
            let outside = [qy + sign * dqy, qz + sign * dqz];
            if outside == [0.0; 2] {
                return true;
            }
            // 符号が反転しても、両端の伝達点と単独の荷重点が揃う場合だけ区間を分ける。
            one_point_between_end_transfers && opposite_on_same_axis(shear, outside)
        })
    }
}

fn unit_transverse_direction([y, z]: [f64; 2]) -> Option<[f64; 2]> {
    let length = y.hypot(z);
    (length.is_finite() && length > DIRECTION_TOLERANCE).then(|| [y / length, z / length])
}

fn supports_transverse_direction(directions: [[f64; 2]; 3], shear: [f64; 2]) -> bool {
    let Some([qy, qz]) = unit_transverse_direction(shear) else {
        return false;
    };
    let mut directions = directions.into_iter().filter_map(unit_transverse_direction);
    let Some([y, z]) = directions.next() else {
        return false;
    };
    (y * qz - z * qy).abs() <= DIRECTION_TOLERANCE
        || directions
            .any(|[other_y, other_z]| (y * other_z - z * other_y).abs() > DIRECTION_TOLERANCE)
}

fn opposite_on_same_axis(inside: [f64; 2], outside: [f64; 2]) -> bool {
    let qi = inside[0].hypot(inside[1]);
    let qo = outside[0].hypot(outside[1]);
    if !(qi > 0.0 && qo > 0.0 && qi.is_finite() && qo.is_finite()) {
        return false;
    }
    let [iy, iz] = inside.map(|q| q / qi);
    let [oy, oz] = outside.map(|q| q / qo);
    iy * oy + iz * oz < 0.0 && (iy * oz - iz * oy).abs() <= DIRECTION_TOLERANCE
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
        if !sine.is_finite() || sine <= DIRECTION_TOLERANCE {
            return None;
        }
        // 軸材の取付き方向だけでは、管の横せん断を受ける反力点とは判断できない。
        transverse_joint |= other.kind == ElementKind::Beam;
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
            end_support_directions: [None; 2],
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
    fn circular_tube_reaction_must_support_the_observed_shear_direction() {
        let mut spans = central_point_load();
        spans.load_points_mm = vec![0.0, 3000.0];
        spans.interior_point_jumps_n.clear();
        spans.end_support_directions[1] = Some([[0.0, 0.8], [0.0; 2], [0.0; 2]]);
        assert!(spans.length_at(&shear(0.5, 50_000.0, 0.0), false).is_err());
        assert_eq!(
            spans.length_at(&shear(0.5, 0.0, 50_000.0), false),
            Ok(3000.0)
        );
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
