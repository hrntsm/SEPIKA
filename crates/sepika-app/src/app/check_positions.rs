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
        let length_mm = self.model.member_length(elem);
        let nominal = prepared_end_positions(elem, length_mm);
        let structure = member_structure_kind(self.model, elem);
        let shape = self.model.element_section(elem)?.shape.as_ref();
        let at_end = |ends: [f64; 2]| {
            ends.into_iter()
                .zip(["i端", "j端"])
                .find_map(|(end, label)| {
                    let matches = if xi == 0.5 || end == 0.5 {
                        xi == end
                    } else {
                        same_qd1_station(end, xi)
                    };
                    matches.then_some(label)
                })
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
        if let Some(name) = at_end(ends).filter(|_| ends[0] < ends[1] || xi != 0.5) {
            return Some(name);
        }
        if xi == 0.5 {
            return Some("中央");
        }
        if kind == MemberKind::Girder && matches!(shape, Some(SectionShape::RcBeamRect { .. })) {
            let geometry =
                sepika_design_jp::rc::beam_qd1_geometry(self.model, self.adjacency(), elem).ok()?;
            rc_beam_qd1_positions(geometry)?;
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

    #[test]
    fn girder_names_ordinary_faces_and_center() {
        let mut model: Model = serde_json::from_str(include_str!(
            "../../tests/fixtures/member_load_direction_rc.json"
        ))
        .unwrap();
        let elem = &mut model.elements[0];
        let id = elem.id;
        elem.rigid_zone.face_i = Some(600.0);
        elem.rigid_zone.face_j = Some(1200.0);
        let labels = CheckPositionLabels::new(&model);
        for (xi, name) in [
            (0.1, Some("i端")),
            (0.5, Some("中央")),
            (0.8, Some("j端")),
            (0.0, None),
            (0.45, None),
        ] {
            assert_eq!(labels.name(id, xi), name, "{xi}");
        }
    }

    #[test]
    fn girder_uses_end_labels_for_faces_at_or_beyond_midspan() {
        let mut model: Model = serde_json::from_str(include_str!(
            "../../tests/fixtures/member_load_direction_rc.json"
        ))
        .unwrap();
        let id = model.elements[0].id;
        model.elements[0].rigid_zone.face_i = Some(0.0);
        model.elements[0].rigid_zone.face_j = Some(4000.0);
        let labels = CheckPositionLabels::new(&model);
        assert_eq!(labels.name(id, 1.0 / 3.0), Some("j端"));
        assert_eq!(labels.name(id, 0.5), Some("中央"));

        model.elements[0].rigid_zone.face_j = Some(3000.0);
        let labels = CheckPositionLabels::new(&model);
        assert_eq!(labels.name(id, 0.5), Some("j端"));
    }
}
