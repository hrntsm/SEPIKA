use super::steel_beam_span::SteelBeamInterval;
use crate::{MemberForcesAt, QdMethod, SeismicQd};
use sepika_core::model::ElementData;
use sepika_solver::common::member_response::StaticMemberLoads;

type Components = [Option<f64>; 6];
type FaceGravity = (f64, [Option<Components>; 2], bool);

pub(super) struct SectionResponse<'a> {
    pub forces: MemberForcesAt,
    pub cut_side: Option<crate::CutSide>,
    pub interval: Option<&'a SteelBeamInterval>,
    pub uses_right: bool,
}

impl<'a> SectionResponse<'a> {
    pub fn new(
        pos: f64,
        forces: Components,
        cut_side: Option<crate::CutSide>,
        interval: Option<&'a SteelBeamInterval>,
        uses_right: bool,
    ) -> Self {
        Self {
            forces: MemberForcesAt::from_available(pos, forces),
            cut_side,
            interval,
            uses_right,
        }
    }

    pub fn face_gravity(&self, faces: &[FaceGravity]) -> Option<Option<Components>> {
        faces
            .iter()
            .find(|(xi, _, _)| *xi == self.forces.pos)
            .map(|(_, sides, inward_right)| {
                let right = if self.cut_side.is_some() {
                    self.uses_right
                } else {
                    *inward_right
                };
                sides[usize::from(right)]
            })
    }

    pub fn design_shear_input(
        &self,
        member: Option<&SeismicQd>,
        face: Option<Option<Components>>,
        elem: &ElementData,
        length_mm: f64,
        loads: Option<&StaticMemberLoads<'_>>,
        n_factor: f64,
    ) -> Option<SeismicQd> {
        let pos = self.forces.pos;
        let mut qd = match member {
            Some(qd) => SeismicQd {
                long_at: Vec::new(),
                ..*qd
            },
            None if face.is_some() => SeismicQd {
                long_at: Vec::new(),
                n_factor,
                n_mechanism: 1.0,
                q_simple: None,
                clear_length: length_mm,
                method: QdMethod::Qd2,
            },
            None => return None,
        };
        let gravity = face.unwrap_or_else(|| {
            let mut records = member?.long_at.iter().filter(|(xi, _)| *xi == pos);
            let (_, left) = records.next()?;
            if records.next().is_some() {
                return None;
            }
            if self.uses_right {
                return Some(
                    loads?
                        .point_load_right_forces(elem, pos, *left)
                        .ok()?
                        .unwrap_or(*left),
                );
            }
            Some(*left)
        });
        qd.long_at.extend(gravity.map(|values| (pos, values)));
        Some(qd)
    }
}
