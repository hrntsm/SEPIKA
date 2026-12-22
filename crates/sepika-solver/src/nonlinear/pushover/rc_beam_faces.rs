//! RC矩形大梁の実柱面で確定断面力と材料の履歴を照合する。
use super::rc_beam_shear::beam_section;
use super::types::{MemberStepState, RcBeamFaceIssue as Issue, RcBeamFaceState};
use sepika_core::adjacency::NodeAdjacency;
use sepika_core::face_distance::girder_column_faces;
use sepika_core::model::Model;
use sepika_core::section_shape::SectionShape;
use sepika_element::behavior::{ElementBehavior, LoadedFrameResponse, RcBeamEndState};
use sepika_element::frame::{fiber::RcBeamFaceSection, rigid_arm::resolve_lengths};

pub(super) struct BeamFaces {
    index: usize,
    width_mm: f64,
    depth_mm: f64,
    ends: [Result<Face, Issue>; 2],
}

struct Face {
    position_mm: f64,
    length_mm: f64,
    independent: Option<Box<RcBeamFaceSection>>,
}

impl BeamFaces {
    pub(super) fn unloaded(
        model: &Model,
        behaviors: &[Box<dyn ElementBehavior>],
        omit_gravity_bending: bool,
    ) -> Vec<Self> {
        let adjacency = NodeAdjacency::primary_frame(model);
        model
            .elements
            .iter()
            .zip(behaviors)
            .enumerate()
            .filter_map(|(index, (elem, behavior))| {
                let SectionShape::RcBeamRect { b, d, .. } =
                    beam_section(model, elem)?.shape.as_ref()?
                else {
                    return None;
                };
                let faces = girder_column_faces(model, elem, &adjacency)?;
                let zone = model.analysis_rigid_zone(elem);
                let ends = std::array::from_fn(|end| {
                    let face = faces[end].as_ref().map_err(|_| Issue::Position)?;
                    let (i, j) = resolve_lengths(
                        zone.rigid_length_i(),
                        zone.rigid_length_j(),
                        face.length_mm,
                    );
                    let flex_position_mm = [i, face.length_mm - j][end];
                    // 長期曲げ省略時も実柱面の検定には確定総応力が必要。
                    let independent =
                        if !omit_gravity_bending && face.position_mm == flex_position_mm {
                            None
                        } else {
                            Some(Box::new(
                                behavior
                                    .rc_beam_face_section(end)
                                    .ok_or(Issue::Unavailable)?,
                            ))
                        };
                    Ok(Face {
                        position_mm: face.position_mm,
                        length_mm: face.length_mm,
                        independent,
                    })
                });
                Some(Self {
                    index,
                    width_mm: *b,
                    depth_mm: *d,
                    ends,
                })
            })
            .collect()
    }

    pub(super) fn record(
        &mut self,
        step: u32,
        responses: &[Option<LoadedFrameResponse>],
        members: &mut [MemberStepState],
    ) {
        let member = &mut members[self.index];
        let response = responses[self.index].as_ref();
        for (end, tracker) in self.ends.iter_mut().enumerate() {
            let result = tracker.as_mut().map_err(|e| *e).and_then(|face| {
                let [n, _, _, _, my, mz] = response
                    .ok_or(Issue::Forces)?
                    .section
                    .at_continuous_section_mm(face.position_mm, face.length_mm)
                    .map_err(|_| Issue::Forces)?;
                let state = match &mut face.independent {
                    Some(section) => section
                        .advance([n, my, mz], self.width_mm, self.depth_mm)
                        .ok_or(Issue::Equilibrium)?,
                    None => match member.rc_beam_ends[end] {
                        RcBeamEndState::Unavailable => return Err(Issue::Unavailable),
                        state => state,
                    },
                };
                Ok(RcBeamFaceState {
                    step,
                    position_mm: face.position_mm,
                    n,
                    my,
                    mz,
                    state,
                })
            });
            if let Err(issue) = result {
                *tracker = Err(issue);
            }
            member.rc_beam_faces[end] = result;
        }
    }
}
