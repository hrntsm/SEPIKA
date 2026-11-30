use std::cell::OnceCell;

use sepika_core::adjacency::NodeAdjacency;
use sepika_core::ids::ElemId;
use sepika_core::model::Model;
use sepika_core::section_shape::SectionShape;
use sepika_core::structure_kind::{member_structure_kind, StructureKind};
use sepika_design_jp::design_position::{
    prepared_end_positions, rc_beam_qd1_positions, same_qd1_station,
};
use sepika_design_jp::MemberKind;

pub(crate) struct CheckPositionLabels<'a> {
    model: &'a Model,
    adjacency: OnceCell<NodeAdjacency>,
}

impl<'a> CheckPositionLabels<'a> {
    pub(crate) fn new(model: &'a Model) -> Self {
        Self {
            model,
            adjacency: OnceCell::new(),
        }
    }

    fn adjacency(&self) -> &NodeAdjacency {
        self.adjacency
            .get_or_init(|| NodeAdjacency::primary_frame(self.model))
    }

    pub(crate) fn name(&self, id: ElemId, xi: f64) -> Option<&'static str> {
        let elem = self.model.element(id)?;
        let kind = MemberKind::try_of_element(elem, self.model).ok()?;
        if !matches!(kind, MemberKind::Column | MemberKind::Girder) {
            return None;
        }
        if xi == 0.5 {
            return Some("中央");
        }
        let length_mm = self.model.member_length(elem);
        let nominal = prepared_end_positions(elem, length_mm);
        let structure = member_structure_kind(self.model, elem);
        let shape = self.model.element_section(elem)?.shape.as_ref();
        let at_end = |ends: [f64; 2]| {
            ends.into_iter()
                .zip(["i端", "j端"])
                .find_map(|(end, label)| same_qd1_station(end, xi).then_some(label))
        };
        let ends = match (kind, structure, shape) {
            (MemberKind::Girder, StructureKind::S, _) => [0.0, 1.0],
            (
                MemberKind::Column,
                StructureKind::Rc,
                Some(SectionShape::RcColumnRect { .. } | SectionShape::RcColumnCircle { .. }),
            ) => sepika_core::face_distance::rc_column_girder_faces(
                self.model,
                elem,
                self.adjacency(),
            )
            .map_or(nominal, |geometry| {
                std::array::from_fn(|side| {
                    geometry.ends[side]
                        .as_ref()
                        .and_then(|end| end.as_ref().ok())
                        .map_or(nominal[side], |face| face.position_mm / face.length_mm)
                })
            }),
            _ => nominal,
        };
        if let Some(name) = at_end(ends) {
            return Some(name);
        }
        if let Some(detail) = self.model.member_detail(id) {
            if detail
                .joints
                .iter()
                .any(|joint| same_qd1_station(joint.distance / length_mm, xi))
            {
                return Some("継手");
            }
            if detail
                .extra_check_positions(&elem.rigid_zone, length_mm)
                .into_iter()
                .any(|pos| same_qd1_station(pos, xi))
            {
                return Some(if xi < 0.5 {
                    "i側ハンチ端"
                } else {
                    "j側ハンチ端"
                });
            }
        }
        if kind == MemberKind::Girder && matches!(shape, Some(SectionShape::RcBeamRect { .. })) {
            let geometry =
                sepika_design_jp::rc::beam_qd1_geometry(self.model, self.adjacency(), elem).ok()?;
            rc_beam_qd1_positions(self.model, elem, geometry)?;
            return at_end(geometry.end_positions);
        }
        None
    }

    #[cfg(feature = "gui")]
    pub(crate) fn display(&self, id: ElemId, xi: f64) -> String {
        self.name(id, xi)
            .map_or_else(|| format!("ξ={xi:.3}"), |name| name.to_owned())
    }

    #[cfg(feature = "gui")]
    pub(crate) fn detail(&self, id: ElemId, xi: f64) -> String {
        self.name(id, xi).map_or_else(
            || format!("ξ={xi:.3}"),
            |name| format!("{name} (ξ={xi:.3})"),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_core::model::{Haunch, MemberDetailAttr, MemberJoint};

    #[test]
    fn src_girder_names_faces_and_input_details_at_their_own_positions() {
        let app = super::super::src_ql_acceptance_tests::src_beam_app(
            true,
            sepika_design_jp::QdMethod::Qd2,
        );
        let mut model = app.core.model;
        let length_mm = model.member_length(&model.elements[0]);
        let elem = &mut model.elements[0];
        let id = elem.id;
        elem.rigid_zone.face_i = Some(0.1 * length_mm);
        elem.rigid_zone.face_j = Some(0.2 * length_mm);
        model.member_detail_attrs.push(MemberDetailAttr {
            haunch_i: Some(Haunch {
                length: 0.1 * length_mm,
                depth_increase: 100.0,
                width_increase: 0.0,
                qd1_face: None,
            }),
            joints: vec![MemberJoint {
                distance: 0.7 * length_mm,
                kind: Default::default(),
            }],
            ..MemberDetailAttr::new(id)
        });
        let labels = CheckPositionLabels::new(&model);
        for (xi, name) in [
            (0.1, Some("i端")),
            (0.2, Some("i側ハンチ端")),
            (0.5, Some("中央")),
            (0.7, Some("継手")),
            (0.8, Some("j端")),
            (0.0, None),
            (0.45, None),
        ] {
            assert_eq!(labels.name(id, xi), name, "{xi}");
        }
    }
}
