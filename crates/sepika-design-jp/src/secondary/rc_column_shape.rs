//! RC柱の部材種別に使う形状。応力評価面、配筋・付着用の長さとは独立に求める。

use super::{ds_group::rc_column_shape_rank, holding_capacity::MemberRank};
use sepika_core::{
    adjacency::NodeAdjacency,
    face_distance::rc_column_plane_faces,
    geom::vec3::{dot, local_frame_axes, norm, sub},
    ids::{ElemId, WallPlateId},
    model::{
        rc_wall_opening_unresolved_reason, wall_is_seismic, ElementData, MemberPosition, Model,
        RcColumnRankMethod, SupportMemberId, WallPlate,
    },
    section_shape::SectionShape,
};
use std::collections::HashMap;

/// 開口と梁面で制限した高さと両側の袖壁。配列は局所軸の負側・正側順。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct ColumnRankShape {
    pub column_side_mm: Result<f64, String>,
    pub envelope_mm: f64,
    pub body_depth_mm: f64,
    pub wings_mm: [f64; 2],
    pub method: RcColumnRankMethod,
}

impl ColumnRankShape {
    pub fn height_mm(&self) -> Result<f64, &str> {
        match self.method {
            RcColumnRankMethod::ColumnSide => self
                .column_side_mm
                .as_ref()
                .copied()
                .map_err(String::as_str),
            RcColumnRankMethod::OpeningEnvelope => Ok(self.envelope_mm),
        }
    }
    pub fn depth_mm(&self) -> f64 {
        match self.method {
            RcColumnRankMethod::ColumnSide => {
                self.body_depth_mm + self.wings_mm[0].max(self.wings_mm[1])
            }
            RcColumnRankMethod::OpeningEnvelope => self.body_depth_mm,
        }
    }
    pub fn ratio(&self) -> Result<f64, &str> {
        let ratio = self.height_mm()? / self.depth_mm();
        if !ratio.is_finite() || ratio <= 0. {
            return Err("内法比を確認できません");
        }
        Ok(ratio)
    }
    /// h₀/Dの条件だけで到達できる種別。FDや最終種別を表さない。
    pub fn shape_rank(&self) -> Option<MemberRank> {
        rc_column_shape_rank(self.ratio().ok()?)
    }
}

/// 端部指定があるときはi・中央・j、ないときは共通断面。
pub fn rank_positions(
    model: &Model,
    member: &ElementData,
) -> &'static [(MemberPosition, &'static str)] {
    if model.has_member_end_sections(member) {
        &[
            (MemberPosition::I, " i端"),
            (MemberPosition::Center, " 中央"),
            (MemberPosition::J, " j端"),
        ]
    } else {
        &[(MemberPosition::Center, "")]
    }
}

struct AttachedWall<'a> {
    plate: &'a WallPlate,
    classification: Result<bool, String>,
}

/// 壁展開済みモデルの壁版と側柱の対応。
pub struct ColumnRankWalls<'a>(HashMap<ElemId, Vec<AttachedWall<'a>>>);
impl<'a> ColumnRankWalls<'a> {
    pub fn new(model: &'a Model) -> Self {
        let origins: HashMap<WallPlateId, _> = model
            .generated_wall_origins
            .iter()
            .filter_map(|(id, plate)| Some((*plate, model.element(*id)?)))
            .collect();
        let mut walls = HashMap::<_, Vec<_>>::new();
        for region in &model.wall_assignment_regions.regions {
            let Some(plate) = region
                .assignment
                .plate()
                .and_then(|id| model.wall_plate(id))
            else {
                continue;
            };
            if model
                .wall_plate_section(plate)
                .is_some_and(|s| model.wall_section_uses_steel(s))
            {
                continue;
            }
            let classification = if let Some(wall) = origins.get(&plate.id) {
                if let Some(reason) = rc_wall_opening_unresolved_reason(wall, model) {
                    Err(reason)
                } else {
                    Ok(wall_is_seismic(wall, model))
                }
            } else if model.wall_plate_becomes_element(plate) {
                Err("壁版の展開を確認できません".into())
            } else {
                Ok(false)
            };
            for edge in &region.boundary {
                if let SupportMemberId::Primary(id) = edge.support {
                    walls.entry(id).or_default().push(AttachedWall {
                        plate,
                        classification: classification.clone(),
                    });
                }
            }
        }
        Self(walls)
    }

    /// 局所y（0）・z（1）の順。梁面・開口の高さは同じ全体Z座標に揃える。
    pub fn evaluate(
        &self,
        model: &Model,
        elem: &ElementData,
        adjacency: &NodeAdjacency,
        axis: usize,
    ) -> Result<ColumnRankShape, String> {
        let body_depth_mm = match model.element_section(elem).and_then(|s| s.shape.as_ref()) {
            Some(SectionShape::RcColumnRect { b, d, .. }) => {
                [*d, *b].get(axis).copied().ok_or("柱の方向が不正です")?
            }
            Some(SectionShape::RcColumnCircle { d, .. }) => *d,
            _ => return Err("RC柱断面を確認できません".into()),
        };
        if !body_depth_mm.is_finite() || body_depth_mm <= 0. {
            return Err("柱せいが不正です".into());
        }
        let &[i, j] = elem.nodes.as_slice() else {
            return Err("柱端節点が不明です".into());
        };
        let coord = |id| model.node(id).map(|n| n.coord).ok_or("節点座標が不明です");
        let [a, b] = model
            .primary_frame_axis_ends(elem)?
            .unwrap_or([coord(i)?, coord(j)?]);
        let axes = local_frame_axes(a, b, elem.local_axis.ref_vector)?;
        if axes[0][2].abs() < 1. - 1e-10 || axis > 1 {
            return Err("鉛直柱の検討方向を確定できません".into());
        }
        let direction = axes[axis + 1];
        let upward = a[2] < b[2];
        let bottom = if upward { i } else { j };
        let faces = rc_column_plane_faces(model, elem, adjacency, axis)
            .ok_or("柱の接合を確認できません")?;
        let [start, end] = faces.ends;
        let mut bounds = [0.; 2];
        for (side, face) in [start, end].into_iter().enumerate() {
            bounds[side] = match face {
                Some(x) => a[2] + axes[0][2] * x?.position_mm,
                None => {
                    let face = [elem.rigid_zone.face_i, elem.rigid_zone.face_j][side]
                        .filter(|x| x.is_finite() && *x >= 0.)
                        .ok_or("構面内の大梁面と柱端フェースを確認できません")?;
                    if side == 0 {
                        a[2] + axes[0][2] * face
                    } else {
                        b[2] - axes[0][2] * face
                    }
                }
            };
        }
        if !upward {
            bounds.swap(0, 1)
        }
        let mut envelope = bounds;
        let mut near = Ok(bounds);
        let mut wings = [None; 2];
        for wall in self.0.get(&elem.id).into_iter().flatten() {
            let plate = wall.plate;
            let nodes = plate
                .column_face_nodes(model)
                .ok_or("壁版の柱際の位置が不明です")?;
            let side = nodes
                .iter()
                .position(|id| *id == bottom)
                .ok_or("柱と壁版の取付位置が不明です")?;
            if plate.slit.column_face[side] {
                continue;
            }
            let origin = coord(bottom)?;
            let span = sub(coord(nodes[1 - side])?, origin);
            let length_mm = norm(span);
            let projection = dot(span, direction) / length_mm;
            if projection.abs() <= 1e-8 {
                continue;
            }
            if !projection.is_finite() || projection.abs() < 1. - 1e-8 {
                return Err("壁の拘束方向を確定できません".into());
            }
            if *wall.classification.as_ref().map_err(Clone::clone)? {
                return Err("耐震壁の側柱（壁面内）".into());
            }
            let OpeningLimits {
                outer,
                closest,
                distance_mm,
            } = opening_limits(plate, side, length_mm, (coord(i)?[2] - coord(j)?[2]).abs())?;
            let sign = usize::from(projection > 0.);
            let eccentricity_mm =
                dot(sub(if upward { a } else { b }, origin), direction) * projection.signum();
            let wing_mm = (distance_mm - body_depth_mm / 2. - eccentricity_mm).max(0.);
            if wings[sign].replace(wing_mm).is_some() {
                return Err("同じ側の壁が重複しています".into());
            }
            let restrict = |mut range: [f64; 2], z: [f64; 2]| {
                if !plate.slit.beam_face[0] {
                    range[0] = range[0].max(origin[2] + z[0]);
                }
                if !plate.slit.beam_face[1] {
                    range[1] = range[1].min(origin[2] + z[1]);
                }
                range
            };
            envelope = restrict(envelope, outer);
            near = near.and_then(|range| closest.map(|opening| restrict(range, opening)));
        }
        Ok(ColumnRankShape {
            column_side_mm: near.and_then(height_mm),
            envelope_mm: height_mm(envelope)?,
            body_depth_mm,
            wings_mm: wings.map(|v| v.unwrap_or(0.)),
            method: model.stress_cfg.rc_column_rank_method,
        })
    }
}

fn height_mm([lo, hi]: [f64; 2]) -> Result<f64, String> {
    let value = hi - lo;
    if value.is_finite() && value > 0. {
        Ok(value)
    } else {
        Err("梁面と左右の開口の共通内法がありません".into())
    }
}

struct OpeningLimits {
    outer: [f64; 2],
    closest: Result<[f64; 2], String>,
    distance_mm: f64,
}

fn opening_limits(
    plate: &WallPlate,
    side: usize,
    length_mm: f64,
    height_mm: f64,
) -> Result<OpeningLimits, String> {
    let mut outer = [f64::INFINITY, f64::NEG_INFINITY];
    let mut closest = Err("柱際開口がありません".into());
    let mut distance_mm = f64::INFINITY;
    for opening in &plate.openings {
        let [x, z, right, top] = opening.rect().ok_or("開口の位置・寸法が不明です")?;
        if x < 0. || z < 0. || right > length_mm + 1e-6 || top > height_mm + 1e-6 {
            return Err("開口が壁版の範囲外です".into());
        }
        outer = [outer[0].min(z), outer[1].max(top)];
        let gap = if side == 0 { x } else { length_mm - right };
        if (gap - distance_mm).abs() <= 1e-6 {
            closest = Err("柱際に同距離の開口が複数あります".into());
        } else if gap < distance_mm {
            closest = Ok([z, top]);
            distance_mm = gap;
        }
    }
    if !distance_mm.is_finite() {
        return Err("無開口壁による柱の拘束を確認できません".into());
    }
    Ok(OpeningLimits {
        outer,
        closest,
        distance_mm,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn 形状条件は丸め前の内法比で決まり単独ではfdにならない() {
        use MemberRank::*;
        for (ratio, rank) in [(2.5, FA), (2.49999, FB), (2., FB), (1.99999, FC), (0.1, FC)] {
            assert_eq!(rc_column_shape_rank(ratio), Some(rank));
        }
        for ratio in [0., -1., f64::NAN, f64::INFINITY] {
            assert_eq!(rc_column_shape_rank(ratio), None)
        }
    }
    #[test]
    fn 圧縮側を入れ替えた厳しい方を使い両側を足さない() {
        let mut shape = ColumnRankShape {
            column_side_mm: Ok(1800.),
            envelope_mm: 2500.,
            body_depth_mm: 600.,
            wings_mm: [300., 200.],
            method: RcColumnRankMethod::default(),
        };
        for wings in [[300., 200.], [200., 300.]] {
            shape.wings_mm = wings;
            assert_eq!(shape.depth_mm(), 900.);
            assert_eq!(shape.shape_rank(), Some(MemberRank::FB));
        }
        shape.column_side_mm = Err("拘束が不明".into());
        assert_eq!(shape.shape_rank(), None);
        shape.method = RcColumnRankMethod::OpeningEnvelope;
        assert_eq!(shape.depth_mm(), 600.);
        assert_eq!(shape.shape_rank(), Some(MemberRank::FA));
    }
}
